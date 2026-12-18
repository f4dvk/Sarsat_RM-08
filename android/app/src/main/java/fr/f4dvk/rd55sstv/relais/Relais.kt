package fr.f4dvk.rd55sstv.relais

import fr.f4dvk.rd55sstv.link.MemChannel
import org.json.JSONObject
import java.io.Reader
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.roundToInt
import kotlin.math.sin
import kotlin.math.sqrt

/** Un relais de la liste téléchargée (hearham.com). */
data class Repeater(
    val id: Int,
    val call: String,
    val lat: Double,
    val lon: Double,
    /** Sortie du relais : ce que le poste reçoit. */
    val rxHz: Long,
    /** Décalage de l'entrée : ce que le poste émet = rxHz + offsetHz. */
    val offsetHz: Long,
    /** « FM », « DMR », « YSF/FM »… en majuscules. */
    val mode: String,
    /** Tonalité à émettre pour ouvrir le relais, en dixièmes de Hz ; 0 = aucune connue. */
    val toneDHz: Int,
    val city: String,
    val operational: Boolean,
) {
    val txHz: Long get() = rxHz + offsetHz

    /** Un poste FM peut s'en servir. */
    val fm: Boolean get() = mode.contains("FM")

    /** 0 = 2 m, 1 = 70 cm, -1 = hors des bandes que les postes couvrent en émission. */
    val band: Int get() = Relais.band(rxHz)

    /**
     * Les postes de l'appli (RD-55, RM-08, UV-5R Mini) savent s'en servir :
     * phonie FM, sortie et entrée dans le 2 m ou le 70 cm (un transpondeur
     * entre ces deux bandes en fait partie). Les relais seulement numériques
     * et les autres bandes ne sont jamais proposés.
     */
    val usable: Boolean get() = if (air) band == 2 else fm && band in 0..1 && Relais.band(txHz) in 0..1

    /** Une fréquence aviation (AM, écoute seule), pas un relais. */
    val air: Boolean get() = mode == "AM"
}

/** Un relais vu d'un point : distance et azimut. */
data class Near(val r: Repeater, val km: Double, val azimuth: Int)

/** Les réglages communs des canaux créés. */
data class ChannelStyle(val powerMw: Int = 1000, val wide: Boolean = false)

object Relais {
    const val URL = "https://hearham.com/api/repeaters/v1"

    fun band(hz: Long): Int = when (hz) {
        in 144_000_000L..148_000_000L -> 0
        in 420_000_000L..450_000_000L -> 1
        in 118_000_000L..137_000_000L -> 2      // bande aviation (phonie AM)
        else -> -1
    }

    /* ---- Fréquences aviation (OurAirports, domaine public) ---- */

    const val AIR_FREQ_URL = "https://davidmegginson.github.io/ourairports-data/airport-frequencies.csv"
    const val AIR_PORT_URL = "https://davidmegginson.github.io/ourairports-data/airports.csv"

    /** Découpe une ligne CSV : champs entre guillemets, guillemet doublé = un guillemet. */
    fun csv(line: String): List<String> {
        val out = ArrayList<String>(20)
        val sb = StringBuilder()
        var q = false
        var i = 0
        while (i < line.length) {
            val c = line[i]
            if (q) {
                if (c == '"') { if (i + 1 < line.length && line[i + 1] == '"') { sb.append('"'); i++ } else q = false }
                else sb.append(c)
            } else when (c) {
                '"' -> q = true
                ',' -> { out.add(sb.toString()); sb.setLength(0) }
                else -> sb.append(c)
            }
            i++
        }
        out.add(sb.toString())
        return out
    }

    /**
     * Les fréquences des aérodromes avec ce à quoi elles servent : le fichier
     * des fréquences (aérodrome, type, description, MHz) est croisé avec celui
     * des aérodromes (position, nom). Le nom du canal est « LFPG TWR » ; seule
     * la phonie de 118 à 137 MHz est gardée. Les numéros sont négatifs, dans
     * une plage à part de ceux du REF.
     */
    fun parseAviation(freqs: Sequence<String>, airports: Sequence<String>): List<Repeater> {
        class F(val ident: String, val type: String, val desc: String, val hz: Long, val id: Int)
        val byPort = HashMap<String, MutableList<F>>()
        var col: Map<String, Int> = emptyMap()
        for ((n, l) in freqs.withIndex()) {
            val p = csv(l)
            if (n == 0) { col = p.withIndex().associate { it.value to it.index }; continue }
            fun g(k: String) = col[k]?.let { p.getOrNull(it) }.orEmpty().trim()
            val hz = Math.round((g("frequency_mhz").toDoubleOrNull() ?: continue) * 1e6)
            val ident = g("airport_ident")
            if (band(hz) != 2 || ident.isEmpty()) continue
            byPort.getOrPut(ident) { ArrayList() }
                .add(F(ident, g("type").uppercase(), g("description"), hz, g("id").toIntOrNull() ?: 0))
        }
        val out = ArrayList<Repeater>(30_000)
        for ((n, l) in airports.withIndex()) {
            val p = csv(l)
            if (n == 0) { col = p.withIndex().associate { it.value to it.index }; continue }
            fun g(k: String) = col[k]?.let { p.getOrNull(it) }.orEmpty().trim()
            val list = byPort[g("ident")] ?: continue
            val lat = g("latitude_deg").toDoubleOrNull() ?: continue
            val lon = g("longitude_deg").toDoubleOrNull() ?: continue
            if (lat !in -90.0..90.0 || lon !in -180.0..180.0) continue
            val name = g("name")
            for (f in list) out.add(Repeater(
                id = -0x40000001 - (f.id and 0x3FFFFFFF),
                call = (f.ident + " " + f.type).trim().take(16), lat = lat, lon = lon, rxHz = f.hz, offsetHz = 0,
                mode = "AM", toneDHz = 0,
                city = clean(if (f.desc.isNotEmpty() && !f.desc.equals(f.type, true)) "${f.desc} · $name" else name),
                operational = true))
        }
        return out
    }

    /**
     * Le relais derrière un canal du poste, pour lui donner une position (et
     * un locator) : mêmes fréquences et même nom d'abord, puis mêmes
     * fréquences (le plus proche du point donné s'il y en a plusieurs), puis
     * le même indicatif dans la même bande (canal corrigé à la main).
     */
    fun match(c: MemChannel, all: List<Repeater>, lat: Double?, lon: Double?): Repeater? {
        if (c.isAprs) return null
        val name = c.name.trim().uppercase()
        val same = all.filter { it.rxHz == c.rxHz && it.txHz == c.txHz }
        same.firstOrNull { it.call == name }?.let { return it }
        if (same.size == 1) return same[0]
        if (same.size > 1)
            return if (lat != null && lon != null) same.minByOrNull { distance(lat, lon, it.lat, it.lon).first }
                   else null
        if (name.length < 4) return null
        return all.filter { it.call == name && band(it.rxHz) == band(c.rxHz) }
            .minByOrNull { abs(it.rxHz - c.rxHz) }
    }

    /**
     * Lit la liste de hearham.com (un tableau JSON d'objets, 10 Mo) sans la
     * tenir entière en mémoire : chaque objet est découpé du flux puis lu seul.
     */
    fun parse(input: Reader, each: (Repeater) -> Unit) {
        val sb = StringBuilder()
        var depth = 0
        var inStr = false
        var esc = false
        val buf = CharArray(16 * 1024)
        while (true) {
            val n = input.read(buf)
            if (n < 0) break
            for (i in 0 until n) {
                val c = buf[i]
                if (depth > 0) sb.append(c)
                if (inStr) {
                    if (esc) esc = false
                    else if (c == '\\') esc = true
                    else if (c == '"') inStr = false
                } else when (c) {
                    '"' -> inStr = true
                    '{' -> { if (depth == 0) sb.append(c); depth++ }
                    '}' -> if (depth > 0 && --depth == 0) {
                        runCatching { one(JSONObject(sb.toString())) }.getOrNull()?.let(each)
                        sb.setLength(0)
                    }
                }
            }
        }
    }

    private fun one(o: JSONObject): Repeater? {
        val f = o.optLong("frequency", 0)
        val lat = o.optDouble("latitude", Double.NaN)
        val lon = o.optDouble("longitude", Double.NaN)
        val call = o.optString("callsign", "").trim().uppercase()
        if (f <= 0 || lat.isNaN() || lon.isNaN() || call.isEmpty()) return null
        if (lat !in -90.0..90.0 || lon !in -180.0..180.0) return null
        return Repeater(
            id = o.optInt("id", 0), call = call, lat = lat, lon = lon, rxHz = f,
            offsetHz = o.optLong("offset", 0),
            mode = o.optString("mode", "").trim().uppercase().replace("NFM", "FM"),
            toneDHz = tone(o.optString("encode", "")),
            city = clean(o.optString("city", "")),
            operational = o.optInt("operational", 1) != 0)
    }

    /* ---- Liste officielle du REF (relais français) ---- */

    const val REF_URL = "https://www.r-e-f.org/index.php?option=com_content&view=article&id=1279&Itemid=492"

    /** Les modes de la liste qui sont de la phonie (les balises, l'APRS, l'ATV… ne font pas des canaux). */
    private val REF_VOICE = setOf("FM", "SVXR", "ECHOLINK", "DMR", "DSTAR", "C4FM", "P25", "TETRA", "")
    private val REF_ROW = Regex("<tr>(.*?)</tr>", RegexOption.DOT_MATCHES_ALL)
    private val REF_CELL = Regex("<td[^>]*>(.*?)</td>", RegexOption.DOT_MATCHES_ALL)
    private val REF_POS = Regex("station\\.php\\?lat=([-0-9.]+)&(?:amp;)?lon=([-0-9.]+)")
    private val REF_TAG = Regex("<[^>]+>")

    private fun refText(cell: String) = REF_TAG.replace(cell, "")
        .replace("&nbsp;", " ").replace('\u00A0', ' ').replace("&amp;", "&").trim()

    /** « 1 267,0000 MHz » → Hz ; 0 si la case est vide. */
    private fun refHz(s: String): Long {
        val v = s.substringBefore("MHz").replace(" ", "").replace(',', '.').toDoubleOrNull() ?: return 0
        return Math.round(v * 1e6)
    }

    /**
     * Lit la page « Liste des relais » du REF : un tableau, une ligne par
     * station. Colonnes : indicatif (son lien porte la position), station,
     * commune, responsable, état, locator, altitude, distance, azimut, bande,
     * émission et réception DU RELAIS, décalage, type, fonction, mode,
     * multimode, ctcss. Les numéros sont négatifs, pour ne pas se mêler à
     * ceux de hearham dans les corrections gardées.
     */
    fun parseRef(html: String): List<Repeater> {
        // un relais à plusieurs modes a une ligne par mode : elles n'en font qu'une
        val out = LinkedHashMap<String, Repeater>(1500)
        for (row in REF_ROW.findAll(html)) {
            val td = REF_CELL.findAll(row.groupValues[1]).map { it.groupValues[1] }.toList()
            if (td.size < 19) continue
            val pos = REF_POS.find(td[1]) ?: continue
            val lat = pos.groupValues[1].toDoubleOrNull() ?: continue
            val lon = pos.groupValues[2].toDoubleOrNull() ?: continue
            val t = td.map(::refText)
            if (!t[2].equals("relais", ignoreCase = true)) continue
            val call = t[1].uppercase()
            val rxHz = refHz(t[11])                 // ce que le relais émet
            if (call.isEmpty() || rxHz <= 0 || lat !in -90.0..90.0 || lon !in -180.0..180.0) continue
            val txHz = refHz(t[12]).takeIf { it > 0 } ?: rxHz
            val m = t[16].uppercase()
            if (m !in REF_VOICE) continue
            val analog = t[14].startsWith("analog", ignoreCase = true) || t[17].isNotEmpty()
            val mode = when (m) {
                "FM", "" -> "FM"
                "SVXR" -> "FM SVXLINK"
                "ECHOLINK" -> "FM ECHOLINK"
                "DSTAR" -> if (analog) "D-STAR/FM" else "D-STAR"
                "C4FM" -> if (analog) "YSF/FM" else "YSF"
                else -> if (analog) "$m/FM" else m
            }
            val hz = t[18].substringBefore("Hz").replace(" ", "")
            val key = "$call/$rxHz/$txHz"
            val r = Repeater(
                id = -1 - (key.hashCode() and 0x3FFFFFFF), call = call, lat = lat, lon = lon,
                rxHz = rxHz, offsetHz = txHz - rxHz, mode = mode, toneDHz = tone(hz),
                // un relais à 1750 Hz s'ouvre par un appel de tonalité, pas par un CTCSS
                city = clean(t[3] + if (hz.startsWith("1750")) " (1750 Hz)" else ""),
                operational = t[5].lowercase() !in setOf("arret", "arrêt", "pause", "projet"))
            val old = out[key]
            out[key] = if (old == null) r else old.copy(
                mode = (old.mode.split('/') + r.mode.split('/')).distinct()
                    .sortedBy { if (it.startsWith("FM")) 1 else 0 }.joinToString("/"),
                toneDHz = if (old.toneDHz > 0) old.toneDHz else r.toneDHz,
                city = if (old.city.length >= r.city.length) old.city else r.city,
                operational = old.operational || r.operational)
        }
        // deux relais différents ne doivent jamais porter le même numéro
        val seen = HashSet<Int>()
        return out.values.map { r -> var id = r.id; while (!seen.add(id)) id--; if (id == r.id) r else r.copy(id = id) }
    }

    /** « 88.5 » → 885 ; « CC1 », « 0 », vide → 0. */
    fun tone(s: String): Int {
        val v = s.trim().replace(',', '.').toDoubleOrNull() ?: return 0
        return if (v in 60.0..260.0) (v * 10).roundToInt() else 0
    }

    private fun clean(s: String) = s.replace('\t', ' ').replace('\n', ' ').replace('\r', ' ').trim()

    /** Une ligne du fichier gardé par l'appli (tabulations). */
    fun line(r: Repeater): String = listOf(r.id, r.call, r.lat, r.lon, r.rxHz, r.offsetHz, r.mode,
        r.toneDHz, if (r.operational) 1 else 0, r.city).joinToString("\t")

    fun fromLine(l: String): Repeater? {
        val p = l.split('\t')
        if (p.size < 10) return null
        return runCatching {
            Repeater(p[0].toInt(), p[1], p[2].toDouble(), p[3].toDouble(), p[4].toLong(), p[5].toLong(),
                p[6], p[7].toInt(), p[9], p[8] == "1")
        }.getOrNull()
    }

    /** Distance (km) et azimut (degrés) du point 1 vers le point 2. */
    fun distance(lat1: Double, lon1: Double, lat2: Double, lon2: Double): Pair<Double, Int> {
        val p1 = Math.toRadians(lat1); val p2 = Math.toRadians(lat2)
        val dl = Math.toRadians(lon2 - lon1)
        val a = sin((p2 - p1) / 2).let { it * it } + cos(p1) * cos(p2) * sin(dl / 2).let { it * it }
        val km = 12742.0 * asin(sqrt(a.coerceIn(0.0, 1.0)))
        val az = Math.toDegrees(atan2(sin(dl) * cos(p2), cos(p1) * sin(p2) - sin(p1) * cos(p2) * cos(dl)))
        return km to ((az.roundToInt() % 360) + 360) % 360
    }

    /**
     * Les relais à [radiusKm] au plus du point, du plus proche au plus loin.
     * [bands] : 0 = 2 m, 1 = 70 cm. Seuls ceux que le poste sait faire
     * ([Repeater.usable]) et qui ne sont pas déclarés hors service.
     */
    fun near(all: List<Repeater>, lat: Double, lon: Double, radiusKm: Int, bands: Set<Int>): List<Near> {
        // tri grossier par la latitude avant le calcul exact
        val dLat = radiusKm / 111.0
        return all.asSequence()
            .filter { it.operational && it.usable && it.band in bands && abs(it.lat - lat) <= dLat }
            .map { val (km, az) = distance(lat, lon, it.lat, it.lon); Near(it, km, az) }
            .filter { it.km <= radiusKm }
            .sortedBy { it.km }
            .toList()
    }

    /** L'indice de la table CTCSS du poste pour une tonalité, -1 si elle n'y est pas. */
    fun toneIndex(dHz: Int): Int {
        if (dHz <= 0) return -1
        val i = MemChannel.CTCSS.indices.minByOrNull { abs(MemChannel.CTCSS[it] - dHz) } ?: return -1
        return if (abs(MemChannel.CTCSS[i] - dHz) <= 5) i else -1
    }

    /**
     * Le canal mémoire d'un relais : réception sur sa sortie, émission sur
     * son entrée, tonalité à l'émission seulement (la réception reste ouverte :
     * tous les relais ne renvoient pas la tonalité).
     */
    fun channel(r: Repeater, style: ChannelStyle = ChannelStyle()): MemChannel =
        // aviation : AM, filtre large, écoute seule (on n'y émet jamais)
        if (r.air) MemChannel(pos = MemChannel.NEW, rxHz = r.rxHz, txHz = r.rxHz, powerMw = 1000, wide = true,
            rxOnly = true, am = true, mode = 1, name = r.call.filter { it.code in 32..126 }.take(16),
            lat = r.lat, lon = r.lon)
        else MemChannel(
        pos = MemChannel.NEW, rxHz = r.rxHz, txHz = r.txHz, powerMw = style.powerMw, wide = style.wide,
        mode = 1, txTone = toneIndex(r.toneDHz), rxTone = -1,
        name = r.call.filter { it.code in 33..126 }.take(16), lat = r.lat, lon = r.lon)

    /** Ce relais est déjà un canal du poste (mêmes fréquences). */
    fun known(r: Repeater, channels: Collection<MemChannel>): Boolean =
        channels.any { !it.isAprs && it.rxHz == r.rxHz && it.txHz == r.txHz }

    /** Locator à 6 caractères d'une position, tout en majuscules (comme sur les postes). */
    fun locator(lat: Double, lon: Double): String {
        val lo = (lon + 180.0).coerceIn(0.0, 359.9999); val la = (lat + 90.0).coerceIn(0.0, 179.9999)
        return buildString {
            append('A' + (lo / 20).toInt()); append('A' + (la / 10).toInt())
            append('0' + ((lo % 20) / 2).toInt()); append('0' + (la % 10).toInt())
            append('A' + ((lo % 2) * 12).toInt()); append('A' + ((la % 1) * 24).toInt())
        }
    }

    /** Le centre d'un locator (4 ou 6 caractères), null s'il est mal écrit. */
    fun fromLocator(s: String): Pair<Double, Double>? {
        val g = s.trim().uppercase()
        if (g.length != 4 && g.length != 6) return null
        if (g[0] !in 'A'..'R' || g[1] !in 'A'..'R' || !g[2].isDigit() || !g[3].isDigit()) return null
        var lon = (g[0] - 'A') * 20.0 + (g[2] - '0') * 2.0 - 180.0
        var lat = (g[1] - 'A') * 10.0 + (g[3] - '0') * 1.0 - 90.0
        if (g.length == 6) {
            if (g[4] !in 'A'..'X' || g[5] !in 'A'..'X') return null
            lon += (g[4] - 'A') / 12.0 + 1 / 24.0
            lat += (g[5] - 'A') / 24.0 + 1 / 48.0
        } else { lon += 1.0; lat += 0.5 }
        return lat to lon
    }
}
