package fr.f4dvk.rd55sstv.sat

import org.json.JSONArray
import org.json.JSONObject
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.time.LocalDate

/**
 * Les satellites du RM-08 : éléments képlériens (TLE de CelesTrak, groupe
 * « amateur »), fréquences (base SatNOGS), et la table envoyée au poste
 * (core/sattable.h du firmware : en-tête de 16 octets, puis 168 octets par
 * satellite, petit-boutiste).
 */

/** Un émetteur, tel qu'il part au poste. */
data class SatTx(
    val downHz: Long,
    val upHz: Long = 0,
    /** CTCSS de la montée, en 0,1 Hz (0 = aucun). */
    val ctcss: Int = 0,
    val mode: Int = SatData.MODE_FM,
    val narrow: Boolean = false,
    val label: String = "",
) {
    fun toJson(): JSONObject = JSONObject().put("d", downHz).put("u", upHz).put("c", ctcss)
        .put("m", mode).put("n", narrow).put("l", label)

    companion object {
        fun fromJson(o: JSONObject) = SatTx(o.optLong("d"), o.optLong("u"), o.optInt("c"),
            o.optInt("m"), o.optBoolean("n"), o.optString("l"))
    }
}

/** Un jeu de deux lignes, et ses éléments. */
data class Tle(val name: String, val norad: Int, val line1: String, val line2: String) {
    /** Époque, en secondes UTC depuis 1970. */
    val epoch: Double get() {
        val yy = line1.substring(18, 20).trim().toInt()
        val year = if (yy < 57) 2000 + yy else 1900 + yy
        val doy = line1.substring(20, 32).trim().toDouble()
        return (LocalDate.of(year, 1, 1).toEpochDay() + doy - 1.0) * 86400.0
    }
    val bstar: Double get() = SatData.expField(line1.substring(53, 61))
    val inclination: Double get() = line2.substring(8, 16).trim().toDouble()
    val raan: Double get() = line2.substring(17, 25).trim().toDouble()
    val eccentricity: Double get() = ("0." + line2.substring(26, 33).trim()).toDouble()
    val argPerigee: Double get() = line2.substring(34, 42).trim().toDouble()
    val meanAnomaly: Double get() = line2.substring(43, 51).trim().toDouble()
    val meanMotion: Double get() = line2.substring(52, 63).trim().toDouble()
}

/** Un satellite de la liste de l'appli. */
data class SatEntry(
    val tle: Tle,
    /** Nom court pour l'écran du poste (16 caractères au plus). */
    val short: String,
    /** Les émetteurs que SatNOGS donne, reçus par le poste. */
    val satnogs: List<SatTx>,
    /** Ceux qui partent au poste : ceux de l'utilisateur, sinon les meilleurs de SatNOGS. */
    val txs: List<SatTx>,
    val edited: Boolean,
    val selected: Boolean,
) {
    val norad: Int get() = tle.norad
}

object SatData {
    const val MODE_FM = 0
    const val MODE_APRS = 1
    const val MODE_CW = 2
    const val MODE_DATA = 3
    const val MODE_LINEAR = 4
    const val MODE_OTHER = 5

    /** Version de la lecture de SatNOGS : une autre fait retélécharger les fréquences. */
    const val TX_VERSION = 2

    const val MAX_SATS = 64
    const val MAX_TX = 4
    const val HEADER = 16
    const val RECORD = 168

    val MODE_NAMES = listOf("FM", "APRS", "CW", "Données", "Linéaire", "Autre")

    /** Le poste reçoit de 108 à 660 MHz et émet sur 136-174 et 400-520 MHz. */
    fun receivable(hz: Long) = hz in 108_000_000L..660_000_000L
    fun transmittable(hz: Long) = hz in 136_000_000L..174_000_000L || hz in 400_000_000L..520_000_000L

    /** Champ « 12345-3 » d'un TLE : 0.12345e-3. */
    fun expField(f: String): Double {
        val s = f.trim()
        if (s.isEmpty()) return 0.0
        val neg = s.startsWith("-")
        val body = s.trimStart('+', '-')
        val k = body.indexOfAny(charArrayOf('-', '+'), 1)
        if (k < 0) return 0.0
        val m = ("0." + body.substring(0, k)).toDoubleOrNull() ?: return 0.0
        val e = body.substring(k).toIntOrNull() ?: return 0.0
        val v = m * Math.pow(10.0, e.toDouble())
        return if (neg) -v else v
    }

    private fun checksumOk(l: String): Boolean {
        if (l.length < 69) return false
        var sum = 0
        for (i in 0 until 68) {
            val c = l[i]
            if (c.isDigit()) sum += c - '0' else if (c == '-') sum += 1
        }
        return (sum % 10) == (l[68] - '0')
    }

    /**
     * Les éléments de CelesTrak et de l'AMSAT réunis : pour chaque satellite,
     * le jeu le plus récent ; et les noms de l'AMSAT (désignations OSCAR).
     */
    fun merge(celestrak: List<Tle>, amsat: List<Tle>): Pair<List<Tle>, Map<Int, String>> {
        val best = LinkedHashMap<Int, Tle>()
        for (t in celestrak + amsat) {
            val cur = best[t.norad]
            if (cur == null || runCatching { t.epoch > cur.epoch }.getOrDefault(false)) best[t.norad] = t
        }
        return best.values.toList() to amsat.associate { it.norad to it.name }
    }

    /** Un fichier de TLE (CelesTrak, AMSAT) : trois lignes par satellite. */
    fun parseTle(text: String): List<Tle> {
        val lines = text.lines().map { it.trimEnd() }.filter { it.isNotEmpty() }
        val out = ArrayList<Tle>()
        var i = 0
        while (i + 2 < lines.size) {
            val n = lines[i]; val l1 = lines[i + 1]; val l2 = lines[i + 2]
            if (l1.startsWith("1 ") && l2.startsWith("2 ") && checksumOk(l1) && checksumOk(l2) &&
                l1.substring(2, 7) == l2.substring(2, 7)) {
                val id = l1.substring(2, 7).trim().toIntOrNull()
                if (id != null && runCatching { Tle(n, id, l1, l2).meanMotion }.isSuccess)
                    out += Tle(n.trim(), id, l1, l2)
                i += 3
            } else i++
        }
        return out
    }

    /**
     * Nom court : la désignation OSCAR entre parenthèses quand il y en a une
     * (« SAUDISAT 1C (SO-50) » → « SO-50 »), « ISS » pour la station.
     */
    fun shortName(name: String, norad: Int): String {
        if (norad == 25544) return "ISS"
        val par = Regex("\\(([A-Z]{1,3}-\\d{1,3})\\)").find(name)?.groupValues?.get(1)
        val s = par ?: name.substringBefore(" (").trim()
        return s.take(16)
    }

    private val CTCSS_RE = Regex("(?:CTCSS|PL|tone)\\s*:?\\s*(\\d{2,3}(?:[.,]\\d)?)\\s*(?:Hz)?", RegexOption.IGNORE_CASE)

    /** Tons de montée que la description de SatNOGS ne donne pas. */
    private val KNOWN_TONES = mapOf(43678 to 1413)      // PO-101 (Diwata-2) : 141,3 Hz

    fun ctcssOf(description: String): Int {
        val m = CTCSS_RE.find(description) ?: return 0
        val v = m.groupValues[1].replace(',', '.').toDoubleOrNull() ?: return 0
        return if (v in 60.0..260.0) (v * 10 + 0.5).toInt() else 0
    }

    private fun bandCode(desc: String): String =
        Regex("Mode\\s+([A-Z](?:/[A-Z])?)\\b").find(desc)?.groupValues?.get(1) ?: ""

    /** Un émetteur de SatNOGS, ou null s'il n'intéresse pas le poste. */
    fun txOf(o: JSONObject): SatTx? {
        if (!o.optBoolean("alive", false) || o.optString("status") != "active") return null
        val down = if (o.isNull("downlink_low")) 0L else o.optLong("downlink_low")
        if (!receivable(down)) return null
        val desc0 = o.optString("description")
        // les canaux de l'équipage de l'ISS (contacts ARISS planifiés) : écoute seule
        val crew = desc0.contains("crew", true)
        val up = if (o.isNull("uplink_low") || crew) 0L else o.optLong("uplink_low")
        val modeTxt = if (o.isNull("mode")) "" else o.optString("mode")
        val desc = o.optString("description")
        val baud = if (o.isNull("baud")) 0.0 else o.optDouble("baud", 0.0)
        val mode = when {
            modeTxt == "FM" || modeTxt == "FMN" || modeTxt == "SSTV" -> MODE_FM
            modeTxt.startsWith("AFSK") && (baud == 0.0 || baud == 1200.0) -> MODE_APRS
            modeTxt == "CW" -> MODE_CW
            modeTxt == "USB" || modeTxt == "LSB" || o.optString("type") == "Transponder" -> MODE_LINEAR
            modeTxt.isEmpty() -> MODE_OTHER
            else -> MODE_DATA
        }
        val band = bandCode(desc)
        val kind = when {
            modeTxt == "SSTV" -> "SSTV"
            mode == MODE_FM && up != 0L -> "relais"
            crew -> "equipage"
            mode == MODE_FM -> "voix"
            mode == MODE_APRS && (desc.contains("APRS", true) || up != 0L) -> "APRS"
            mode == MODE_APRS -> "TLM 1k2"
            mode == MODE_CW -> "balise"
            mode == MODE_LINEAR -> "transp."
            baud >= 1000.0 -> "TLM %dk%d".format((baud / 1000).toInt(), ((baud % 1000) / 100).toInt())
            else -> "TLM"
        }
        val label = (if (band.isNotEmpty()) "$band $kind" else kind).take(11)
        return SatTx(down, up, ctcssOf(desc), mode, modeTxt == "FMN", label)
    }

    /** L'ordre de préférence pour le poste : ce qu'il peut faire d'abord. */
    private fun rank(t: SatTx): Int = when {
        t.mode == MODE_FM && t.upHz != 0L && transmittable(t.upHz) -> 0
        t.mode == MODE_APRS && t.upHz != 0L && transmittable(t.upHz) -> 1
        t.mode == MODE_FM -> 2
        t.mode == MODE_APRS -> 3
        t.mode == MODE_CW -> 4
        t.mode == MODE_DATA -> 5
        else -> 6
    }

    /**
     * La réponse de SatNOGS (tous les émetteurs vivants) : pour chaque
     * satellite de [ids], ses émetteurs reçus par le poste, du plus utile au
     * moins utile, sans doublon.
     */
    fun parseSatnogs(json: String, ids: Set<Int>): Map<Int, List<SatTx>> {
        val arr = JSONArray(json)
        val out = HashMap<Int, MutableList<SatTx>>()
        for (i in 0 until arr.length()) {
            val o = arr.optJSONObject(i) ?: continue
            val id = o.optInt("norad_cat_id", -1)
            if (id !in ids) continue
            var t = txOf(o) ?: continue
            if (t.ctcss == 0 && t.upHz != 0L) KNOWN_TONES[id]?.let { t = t.copy(ctcss = it) }
            val l = out.getOrPut(id) { ArrayList() }
            if (l.none { it.downHz == t.downHz && it.upHz == t.upHz && it.mode == t.mode }) l += t
        }
        return out.mapValues { (_, l) -> l.sortedBy { rank(it) } }
    }

    fun txsToJson(m: Map<Int, List<SatTx>>): String {
        val o = JSONObject()
        for ((k, l) in m) o.put(k.toString(), JSONArray().apply { l.forEach { put(it.toJson()) } })
        return o.toString()
    }

    fun txsFromJson(s: String): Map<Int, List<SatTx>> {
        val o = runCatching { JSONObject(s) }.getOrNull() ?: return emptyMap()
        val out = HashMap<Int, List<SatTx>>()
        for (k in o.keys()) {
            val a = o.optJSONArray(k) ?: continue
            val id = k.toIntOrNull() ?: continue
            out[id] = (0 until a.length()).mapNotNull { a.optJSONObject(it)?.let(SatTx::fromJson) }
        }
        return out
    }

    /** Choisi d'office : un relais FM ou un digipeater APRS que le poste peut contacter. */
    fun workable(txs: List<SatTx>): Boolean =
        txs.any { (it.mode == MODE_FM || it.mode == MODE_APRS) && it.upHz != 0L && transmittable(it.upHz) }

    /** Ce qui part au poste pour un satellite : quatre émetteurs au plus. */
    fun pick(satnogs: List<SatTx>): List<SatTx> = satnogs.take(MAX_TX)

    /** La table pour le poste (core/sattable.h). */
    fun build(entries: List<SatEntry>, made: Long): ByteArray {
        val sel = entries.filter { it.selected && it.txs.isNotEmpty() }.take(MAX_SATS)
        val b = ByteBuffer.allocate(HEADER + sel.size * RECORD).order(ByteOrder.LITTLE_ENDIAN)
        b.put("SATS".toByteArray(Charsets.US_ASCII))
        b.put(1)
        b.put(sel.size.toByte())
        b.putShort(RECORD.toShort())
        b.putInt(made.toInt())
        b.putInt(0)
        for (e in sel) {
            val at = b.position()
            val name = e.short.toByteArray(Charsets.ISO_8859_1).copyOf(16)
            b.put(name)
            b.putInt(e.norad)
            b.putInt(0)
            val t = e.tle
            b.putDouble(t.epoch)
            b.putDouble(t.meanMotion)
            b.putFloat(t.inclination.toFloat())
            b.putFloat(t.raan.toFloat())
            b.putFloat(t.eccentricity.toFloat())
            b.putFloat(t.argPerigee.toFloat())
            b.putFloat(t.meanAnomaly.toFloat())
            b.putFloat(t.bstar.toFloat())
            val txs = e.txs.take(MAX_TX)
            b.put(txs.size.toByte())
            b.put(ByteArray(7))
            for (k in 0 until MAX_TX) {
                val x = txs.getOrNull(k)
                if (x == null) { b.put(ByteArray(24)); continue }
                b.putInt(x.downHz.toInt())
                b.putInt(x.upHz.toInt())
                b.putShort(x.ctcss.toShort())
                b.put(x.mode.toByte())
                b.put((if (x.narrow) 1 else 0).toByte())
                b.put(x.label.toByteArray(Charsets.ISO_8859_1).copyOf(12))
            }
            check(b.position() - at == RECORD)
        }
        return b.array()
    }
}
