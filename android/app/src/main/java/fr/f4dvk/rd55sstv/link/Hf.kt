package fr.f4dvk.rd55sstv.link

/** Un message FT8 décodé par le poste (HFREAD). */
data class Ft8Msg(
    val seq: Long,                // son numéro dans le poste (depuis le démarrage)
    val sod: Long,                // seconde UTC du jour de son créneau, -1 inconnue
    val snr: Int,                 // dB dans 2500 Hz
    val dt: Int,                  // décalage, dixièmes de seconde
    val hz: Int,                  // fréquence audio
    val text: String,
    val at: Long,                 // arrivée dans l'appli (ms)
    /** Son numéro dans l'appli, unique : celui du poste repart à 1 quand il
     *  redémarre, la liste plantait sur deux messages de même numéro. */
    val uid: Long = 0,
) {
    /** Indicatif et locator portés par le message, s'il y en a un. */
    val grid: Pair<String, String>? by lazy { HfParse.callGrid(text) }
}

/** Une station FT8 dont le locator a été entendu : placée sur la carte. */
data class Ft8Spot(
    val call: String,
    val grid: String,
    val lat: Double,              // centre du carré
    val lon: Double,
    val snr: Int,
    val hz: Int,
    val text: String,             // le dernier message de cette station
    val at: Long,
    val count: Int = 1,
)

/** Le récepteur HF du poste et ce que ses décodeurs ont sorti. */
data class HfUi(
    val open: Boolean = false,    // l'écran HF du poste est ouvert
    val dec: Int = 0,             // 0 aucun, 1 FT8, 2 SSTV, 3 CW, 4 RTTY, 5 FT4, 6 APRS 300 Bd
    val mode: Int = 0,            // enum si4732_mode : 1 FM, 2 AM, 3 LSB, 4 USB
    val hz: Long = 0,
    val clock: Int = 0,           // horloge FT8 / FT4 : 0 aucune, 1 manuelle, 2 GPS
    val status: String = "",      // ligne d'état CW / RTTY / APRS
    val ft8: List<Ft8Msg> = emptyList(),   // récent en tête
    val text: String = "",        // texte CW / RTTY / APRS reçu
    val at: Long = 0,             // dernière réponse
) {
    val decName: String get() = DECS.getOrElse(dec) { "?" }
    val modeName: String get() = MODES.getOrElse(mode) { "?" }

    companion object {
        val DECS = arrayOf("aucun", "FT8", "SSTV", "CW", "RTTY", "FT4", "APRS 300 Bd")
        val MODES = arrayOf("--", "FM", "AM", "LSB", "USB")
        const val FT8_KEEP = 400
        const val TEXT_KEEP = 6000
    }
}

/** Une réponse HFREAD décodée (btlink_RD55.h). */
data class HfReply(
    val open: Boolean,
    val dec: Int,
    val clock: Int,
    val mode: Int,
    val hz: Long,
    val ft8Newest: Long,
    val ft8First: Long,
    val ft8: List<Ft8Msg>,
    val txtTotal: Long,
    val txtStart: Long,
    val text: String,
    val status: String,
)

object HfParse {
    private val GRID = Regex("^[A-R]{2}[0-9]{2}$")

    private fun u8(p: ByteArray, a: Int) = p[a].toInt() and 0xFF
    private fun u16(p: ByteArray, a: Int) = u8(p, a) or (u8(p, a + 1) shl 8)
    private fun u32(p: ByteArray, a: Int) = u16(p, a).toLong() or (u16(p, a + 2).toLong() shl 16)

    /** La réponse du poste, null si elle est tronquée. */
    fun reply(p: ByteArray, now: Long = System.currentTimeMillis()): HfReply? {
        if (p.size < 25) return null
        val sl = u8(p, 24)
        var k = 25 + sl
        if (k > p.size) return null
        val status = String(p, 25, sl, Charsets.ISO_8859_1)
        val first = u32(p, 10)
        val nf = u8(p, 14)
        val msgs = ArrayList<Ft8Msg>(nf)
        for (i in 0 until nf) {
            if (k + 9 > p.size) return null
            val tl = u8(p, k + 8)
            if (k + 9 + tl > p.size) return null
            val sod = u32(p, k)
            msgs += Ft8Msg(seq = first + i, sod = if (sod == 0xFFFFFFFFL) -1 else sod,
                snr = p[k + 4].toInt(), dt = p[k + 5].toInt(), hz = u16(p, k + 6),
                text = String(p, k + 9, tl, Charsets.ISO_8859_1).trim(), at = now)
            k += 9 + tl
        }
        val nt = u8(p, 23)
        if (k + nt > p.size) return null
        val f = u8(p, 0)
        return HfReply(open = f and 1 != 0, dec = (f shr 1) and 7, clock = (f shr 4) and 3,
            mode = u8(p, 1), hz = u32(p, 2), ft8Newest = u32(p, 6), ft8First = first, ft8 = msgs,
            txtTotal = u32(p, 15), txtStart = u32(p, 19),
            text = String(p, k, nt, Charsets.ISO_8859_1), status = status)
    }

    /**
     * L'indicatif et le locator d'un message FT8 standard : « CQ F4DVK JN18 »,
     * « CQ DX F4DVK JN18 », « F4ABC F4DVK JN18 », « F4ABC F4DVK R JN18 ».
     * Le locator est le dernier mot (4 caractères, RR73 n'en est pas un),
     * l'indicatif celui qui le précède.
     */
    fun callGrid(text: String): Pair<String, String>? {
        val w = text.trim().split(Regex("\\s+"))
        if (w.size < 2) return null
        val g = w.last().uppercase()
        if (!GRID.matches(g) || g == "RR73") return null
        var i = w.size - 2
        if (w[i] == "R" && i > 0) i--
        val call = w[i].removePrefix("<").removeSuffix(">").uppercase()
        if (!isCall(call)) return null
        return call to g
    }

    /** Un indicatif plausible : lettres et chiffres (un / pour les portables), au moins un de chaque. */
    fun isCall(s: String): Boolean {
        if (s.length !in 3..11) return false
        if (!s.all { it.isLetterOrDigit() || it == '/' }) return false
        return s.any { it.isDigit() } && s.any { it.isLetter() }
    }

    /** Le centre d'un carré de 4 caractères : (latitude, longitude). */
    fun center(grid: String): Pair<Double, Double> {
        val g = grid.uppercase()
        val lon = (g[0] - 'A') * 20.0 - 180.0 + (g[2] - '0') * 2.0 + 1.0
        val lat = (g[1] - 'A') * 10.0 - 90.0 + (g[3] - '0') * 1.0 + 0.5
        return lat to lon
    }
}
