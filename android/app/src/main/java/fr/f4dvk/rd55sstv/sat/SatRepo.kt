package fr.f4dvk.rd55sstv.sat

import android.content.Context
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject
import java.io.File
import java.net.HttpURLConnection
import java.net.URL

/** Ce que l'onglet Satellites montre. */
data class SatUi(
    val entries: List<SatEntry> = emptyList(),
    /** Derniers téléchargements réussis (ms), 0 jamais. */
    val tleAt: Long = 0,
    val txAt: Long = 0,
    val downloading: Boolean = false,
    val error: String = "",
    /** Une source n'a pas répondu, l'autre si (ou les données d'avant servent). */
    val warn: String = "",
    /** Date de la table actuelle (s UTC) : le poste a la même quand il est à jour. */
    val made: Long = 0,
    val selected: Int = 0,
    val auto: Boolean = true,
)

/**
 * Les données des satellites de l'appli : téléchargées de CelesTrak (éléments)
 * et de SatNOGS (fréquences), gardées dans les fichiers de l'appli, avec le
 * choix et les modifications de l'utilisateur, qui passent avant SatNOGS.
 */
class SatRepo(context: Context) {
    private val dir = File(context.filesDir, "sat").apply { mkdirs() }
    private val tleFile = File(dir, "amateur.tle")          // CelesTrak
    private val amsatFile = File(dir, "amsat.tle")
    private val txFile = File(dir, "satnogs.json")
    private val userFile = File(dir, "user.json")
    private val prefs = context.getSharedPreferences("sat", Context.MODE_PRIVATE)
    private val lock = Mutex()

    private val _ui = MutableStateFlow(SatUi(auto = prefs.getBoolean("auto", true)))
    val ui: StateFlow<SatUi> = _ui

    private var tles: List<Tle> = emptyList()               // les deux réunies
    private var tlesC: List<Tle> = emptyList()
    private var tlesA: List<Tle> = emptyList()
    private var amsatNames: Map<Int, String> = emptyMap()
    private var satnogs: Map<Int, List<SatTx>> = emptyMap()
    /** Choix de l'utilisateur : null = jamais touché (choix d'office). */
    private var selection: MutableSet<Int>? = null
    private val edits = HashMap<Int, List<SatTx>>()

    init {
        runCatching { if (tleFile.exists()) tlesC = SatData.parseTle(tleFile.readText()) }
        runCatching { if (amsatFile.exists()) tlesA = SatData.parseTle(amsatFile.readText()) }
        merge()
        runCatching { if (txFile.exists()) satnogs = SatData.txsFromJson(txFile.readText()) }
        runCatching {
            if (userFile.exists()) {
                val o = JSONObject(userFile.readText())
                o.optJSONArray("sel")?.let { a -> selection = (0 until a.length()).map { a.optInt(it) }.toMutableSet() }
                o.optJSONObject("edit")?.let { e ->
                    for (k in e.keys()) {
                        val a = e.optJSONArray(k) ?: continue
                        val id = k.toIntOrNull() ?: continue
                        edits[id] = (0 until a.length()).mapNotNull { a.optJSONObject(it)?.let(SatTx::fromJson) }
                    }
                }
            }
        }
        rebuild()
    }

    private fun saveUser() {
        val o = JSONObject()
        selection?.let { s -> o.put("sel", JSONArray().apply { s.forEach { put(it) } }) }
        val e = JSONObject()
        for ((k, l) in edits) e.put(k.toString(), JSONArray().apply { l.forEach { put(it.toJson()) } })
        o.put("edit", e)
        runCatching { userFile.writeText(o.toString()) }
    }

    private fun merge() {
        val (l, n) = SatData.merge(tlesC, tlesA)
        tles = l
        amsatNames = n
    }

    /** La liste, et la date de la table (nouvelle quand son contenu change). */
    private fun rebuild() {
        val entries = tles.map { t ->
            val sn = satnogs[t.norad].orEmpty()
            val ed = edits[t.norad]
            val txs = ed ?: SatData.pick(sn)
            val sel = selection?.contains(t.norad) ?: SatData.workable(sn)
            val short = SatData.shortName(amsatNames[t.norad] ?: t.name, t.norad)
            SatEntry(t, short, sn, txs, ed != null, sel)
        }.sortedWith(compareBy({ !it.selected }, { it.satnogs.isEmpty() && !it.edited }, { it.short }))
        val body = SatData.build(entries, 0).contentHashCode()
        var made = prefs.getLong("made", 0)
        if (body != prefs.getInt("hash", 0) || made == 0L) {
            made = System.currentTimeMillis() / 1000
            prefs.edit().putInt("hash", body).putLong("made", made).apply()
        }
        _ui.update { it.copy(entries = entries, made = made, tleAt = prefs.getLong("tleAt", 0),
            txAt = prefs.getLong("txAt", 0), selected = entries.count { e -> e.selected && e.txs.isNotEmpty() }) }
    }

    /** La table pour le poste, null s'il n'y a rien à envoyer. */
    fun table(): ByteArray? {
        val u = _ui.value
        if (u.entries.none { it.selected && it.txs.isNotEmpty() }) return null
        return SatData.build(u.entries, u.made)
    }

    fun setSelected(norad: Int, on: Boolean) {
        val cur = selection ?: _ui.value.entries.filter { it.selected }.map { it.norad }.toMutableSet()
        if (on) {
            if (cur.size >= SatData.MAX_SATS) {
                _ui.update { it.copy(error = "${SatData.MAX_SATS} satellites au plus dans le poste.") }
                return
            }
            cur += norad
        } else cur -= norad
        selection = cur
        saveUser()
        rebuild()
    }

    /** Les émetteurs d'un satellite ; null rend ceux de SatNOGS. */
    fun setTxs(norad: Int, txs: List<SatTx>?) {
        if (txs == null) edits.remove(norad) else edits[norad] = txs.take(SatData.MAX_TX)
        saveUser()
        rebuild()
    }

    fun setAuto(on: Boolean) {
        prefs.edit().putBoolean("auto", on).apply()
        _ui.update { it.copy(auto = on) }
    }

    fun clearError() = _ui.update { it.copy(error = "", warn = "") }

    private fun fetch(url: String): String {
        val c = URL(url).openConnection() as HttpURLConnection
        c.connectTimeout = 15_000
        c.readTimeout = 60_000
        // un client générique : rien de l'utilisateur ne part
        c.setRequestProperty("User-Agent", "Sarsat-RM08-app")
        try {
            if (c.responseCode != 200) throw java.io.IOException("HTTP ${c.responseCode}")
            return c.inputStream.bufferedReader().use { it.readText() }
        } finally { c.disconnect() }
    }

    /**
     * Télécharge ce qui est trop vieux (éléments : 12 h, fréquences : 7 jours),
     * ou tout avec [force]. Rend vrai si quelque chose a changé.
     */
    suspend fun refresh(force: Boolean = false): Boolean = lock.withLock {
        val now = System.currentTimeMillis()
        val tleOld = force || tles.isEmpty() || now - prefs.getLong("tleAt", 0) > 12 * 3600_000L
        val txOld = force || satnogs.isEmpty() || now - prefs.getLong("txAt", 0) > 7 * 86400_000L ||
            prefs.getInt("txVer", 0) != SatData.TX_VERSION
        if (!tleOld && !txOld) return false
        _ui.update { it.copy(downloading = true, error = "", warn = "") }
        val miss = ArrayList<String>()
        var changed = false
        fun why(e: Throwable) = e.message ?: e.javaClass.simpleName
        withContext(Dispatchers.IO) {
            // deux sources : CelesTrak (groupe amateur) et l'AMSAT ; l'une
            // suffit quand l'autre est en panne (CelesTrak, 503, 2026-12-07)
            if (tleOld) {
                var got = 0
                runCatching {
                    val txt = fetch(CELESTRAK)
                    val l = SatData.parseTle(txt)
                    if (l.size < 10) throw java.io.IOException("réponse inattendue")
                    tleFile.writeText(txt)
                    tlesC = l
                    got++
                }.onFailure { miss += "CelesTrak (${why(it)})" }
                runCatching {
                    val txt = fetch(AMSAT)
                    val l = SatData.parseTle(txt)
                    if (l.size < 10) throw java.io.IOException("réponse inattendue")
                    amsatFile.writeText(txt)
                    tlesA = l
                    got++
                }.onFailure { miss += "AMSAT (${why(it)})" }
                if (got > 0) {
                    merge()
                    prefs.edit().putLong("tleAt", System.currentTimeMillis()).apply()
                    changed = true
                }
            }
            if (txOld && tles.isNotEmpty()) runCatching {
                val m = SatData.parseSatnogs(fetch(SATNOGS), tles.map { it.norad }.toSet())
                if (m.isEmpty()) throw java.io.IOException("réponse inattendue")
                txFile.writeText(SatData.txsToJson(m))
                satnogs = m
                prefs.edit().putLong("txAt", System.currentTimeMillis()).putInt("txVer", SatData.TX_VERSION).apply()
                changed = true
            }.onFailure { miss += "SatNOGS (${why(it)})" }
        }
        rebuild()
        val txt = if (miss.isEmpty()) "" else "Injoignable : " + miss.joinToString(", ")
        // rouge quand il n'y a rien à montrer, orange quand les autres données servent
        val none = tles.isEmpty() || satnogs.isEmpty()
        _ui.update { it.copy(downloading = false, error = if (none) txt else "", warn = if (none) "" else txt) }
        changed
    }

    companion object {
        const val CELESTRAK = "https://celestrak.org/NORAD/elements/gp.php?GROUP=amateur&FORMAT=tle"
        const val AMSAT = "https://www.amsat.org/tle/current/nasabare.txt"
        const val SATNOGS = "https://db.satnogs.org/api/transmitters/?format=json&alive=true&status=active"
    }
}
