package fr.f4dvk.rd55sstv.relais

import android.content.Context
import fr.f4dvk.rd55sstv.link.MemChannel
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.withContext
import java.io.File
import java.net.HttpURLConnection
import java.net.URL

/** D'où vient la liste des relais. */
enum class RelaisSource(val label: String, val file: String, val about: String) {
    /** La liste officielle des relais français, tenue par le REF. */
    REF("REF (France)", "relais_ref.tsv", "Liste officielle du REF (r-e-f.org), France seulement."),
    /** Liste mondiale libre, tenue par ses utilisateurs : des erreurs. */
    HEARHAM("hearham (monde)", "relais.tsv", "hearham.com, liste mondiale tenue par ses utilisateurs : des erreurs."),
    /** Fréquences des aérodromes avec leur usage (tour, ATIS, approche…), en écoute AM. */
    AVIATION("Aviation", "relais_avia.tsv",
        "Fréquences des aérodromes (OurAirports, monde) : tour, sol, ATIS, approche… Écoute AM seulement."),
}

data class RelaisUi(
    val source: RelaisSource = RelaisSource.REF,
    /** Relais gardés par l'appli pour cette source. */
    val count: Int = 0,
    /** Date du dernier téléchargement réussi (ms), 0 jamais. */
    val at: Long = 0,
    val downloading: Boolean = false,
    /** Octets reçus pendant le téléchargement. */
    val received: Long = 0,
    val error: String = "",
    /** Change à chaque nouvelle liste (la recherche est refaite). */
    val version: Int = 0,
)

/**
 * La liste des relais, d'une source au choix, téléchargée à la demande et
 * gardée réduite dans les fichiers de l'appli (une par source).
 */
class RelaisRepo(context: Context) {
    private val dir = context.filesDir
    private val prefs = context.getSharedPreferences("relais", Context.MODE_PRIVATE)

    private fun at(s: RelaisSource) = prefs.getLong(if (s == RelaisSource.HEARHAM) "at" else "at_${s.name}", 0)

    private val _ui = MutableStateFlow(run {
        val s = runCatching { RelaisSource.valueOf(prefs.getString("src", "REF")!!) }.getOrDefault(RelaisSource.REF)
        RelaisUi(source = s, at = at(s))
    })
    val ui: StateFlow<RelaisUi> = _ui

    /* Corrections de l'utilisateur (les listes ont des erreurs) : le canal tel
     * qu'il l'a réglé, par numéro de relais ; gardées d'une fois sur l'autre
     * et d'un téléchargement à l'autre. */
    private val editFile = File(dir, "relais_edits.tsv")
    private val _edits = MutableStateFlow(readEdits())
    val edits: StateFlow<Map<Int, MemChannel>> = _edits

    private fun readEdits(): Map<Int, MemChannel> = runCatching {
        if (!editFile.exists()) emptyMap()
        else editFile.readLines().mapNotNull { l ->
            val p = l.split('\t')
            val id = p.getOrNull(0)?.toIntOrNull() ?: return@mapNotNull null
            val hex = p.getOrNull(1) ?: return@mapNotNull null
            if (hex.length != 68 && hex.length != 2 * MemChannel.WIRE) return@mapNotNull null
            val b = ByteArray(hex.length / 2) { hex.substring(it * 2, it * 2 + 2).toInt(16).toByte() }
            id to MemChannel.parse(MemChannel.NEW, b, 0)
        }.toMap()
    }.getOrDefault(emptyMap())

    /** Garde la correction d'un relais ; null : revient aux données de la liste. */
    fun setEdit(id: Int, c: MemChannel?) {
        val m = if (c == null) _edits.value - id else _edits.value + (id to c.copy(pos = MemChannel.NEW))
        _edits.value = m
        runCatching {
            editFile.writeText(m.entries.joinToString("") { (k, v) ->
                "$k\t" + v.wire().joinToString("") { "%02x".format(it.toInt() and 0xFF) } + "\n" })
        }
    }

    @Volatile var all: List<Repeater> = emptyList()
        private set
    @Volatile private var loaded: RelaisSource? = null

    /** Relit le fichier gardé de la source en cours (une fois par source). */
    suspend fun load() {
        val s = _ui.value.source
        if (loaded == s) return
        loaded = s
        val l = withContext(Dispatchers.IO) {
            runCatching {
                val f = File(dir, s.file)
                if (f.exists()) f.useLines { q -> q.mapNotNull(Relais::fromLine).toList() } else emptyList()
            }.getOrDefault(emptyList())
        }
        if (_ui.value.source != s) return
        all = l
        _ui.update { it.copy(count = l.size, at = at(s), version = it.version + 1) }
    }

    suspend fun setSource(s: RelaisSource) {
        if (_ui.value.source == s || _ui.value.downloading) return
        prefs.edit().putString("src", s.name).apply()
        all = emptyList()
        _ui.update { it.copy(source = s, count = 0, at = at(s), error = "", version = it.version + 1) }
        load()
    }

    suspend fun download() {
        val u = _ui.value
        if (u.downloading) return
        val s = u.source
        _ui.update { it.copy(downloading = true, received = 0, error = "") }
        val got = withContext(Dispatchers.IO) {
            runCatching {
                val out = when (s) {
                    RelaisSource.HEARHAM -> fetchHearham()
                    RelaisSource.REF -> fetchRef()
                    RelaisSource.AVIATION -> fetchAviation()
                }
                val f = File(dir, s.file)
                val tmp = File(f.path + ".tmp")
                tmp.bufferedWriter().use { w -> out.forEach { w.write(Relais.line(it)); w.write("\n") } }
                if (!tmp.renameTo(f)) { f.delete(); tmp.renameTo(f) }
                out
            }
        }
        got.onSuccess { l ->
            val now = System.currentTimeMillis()
            prefs.edit().putLong(if (s == RelaisSource.HEARHAM) "at" else "at_${s.name}", now).apply()
            if (_ui.value.source == s) {
                all = l
                loaded = s
                _ui.update { it.copy(count = l.size, at = now, downloading = false, version = it.version + 1) }
            } else _ui.update { it.copy(downloading = false) }
        }.onFailure { e ->
            _ui.update { it.copy(downloading = false,
                error = "Téléchargement impossible : ${e.message ?: e.javaClass.simpleName}.") }
        }
    }

    /** Un flux qui compte ce qu'il lit, pour l'avancement affiché. */
    private fun counting(input: java.io.InputStream): java.io.InputStream {
        var bytes = 0L
        var shown = 0L
        return object : java.io.FilterInputStream(input) {
            override fun read(b: ByteArray, off: Int, len: Int): Int {
                val n = super.read(b, off, len)
                if (n > 0) {
                    bytes += n
                    if (bytes - shown > 100_000) { shown = bytes; _ui.update { it.copy(received = bytes) } }
                }
                return n
            }
        }
    }

    private fun fetchHearham(): List<Repeater> {
        val c = URL(Relais.URL).openConnection() as HttpURLConnection
        c.connectTimeout = 15_000
        c.readTimeout = 30_000
        c.setRequestProperty("User-Agent", "Sarsat-RM08-app")
        try {
            if (c.responseCode != 200) error("réponse ${c.responseCode}")
            val out = ArrayList<Repeater>(30_000)
            counting(c.inputStream).reader(Charsets.UTF_8).use { r -> Relais.parse(r) { out.add(it) } }
            if (out.size < 100) error("liste incomplète (${out.size} relais)")
            return out
        } finally { c.disconnect() }
    }

    /** Les deux fichiers d'OurAirports (1,3 Mo de fréquences, 13 Mo d'aérodromes), lus ligne à ligne. */
    private fun fetchAviation(): List<Repeater> {
        fun <T> lines(url: String, use: (Sequence<String>) -> T): T {
            val c = URL(url).openConnection() as HttpURLConnection
            c.connectTimeout = 15_000
            c.readTimeout = 30_000
            c.setRequestProperty("User-Agent", "Sarsat-RM08-app")
            try {
                if (c.responseCode != 200) error("réponse ${c.responseCode}")
                return counting(c.inputStream).bufferedReader(Charsets.UTF_8).useLines(use)
            } finally { c.disconnect() }
        }
        val freqs = lines(Relais.AIR_FREQ_URL) { it.toList() }
        val out = lines(Relais.AIR_PORT_URL) { Relais.parseAviation(freqs.asSequence(), it) }
        if (out.size < 100) error("liste incomplète (${out.size} fréquences)")
        return out
    }

    /** La page « Liste des relais » du REF (2,4 Mo), lue en entier puis dépouillée. */
    private fun fetchRef(): List<Repeater> {
        val c = URL(Relais.REF_URL).openConnection() as HttpURLConnection
        c.connectTimeout = 15_000
        c.readTimeout = 30_000
        c.setRequestProperty("User-Agent", "Sarsat-RM08-app")
        try {
            if (c.responseCode != 200) error("réponse ${c.responseCode}")
            val text = counting(c.inputStream).reader(Charsets.UTF_8).use { it.readText() }
            val out = Relais.parseRef(text)
            if (out.size < 100) error("liste du REF illisible (${out.size} relais) : la page a peut-être changé")
            return out
        } finally { c.disconnect() }
    }
}
