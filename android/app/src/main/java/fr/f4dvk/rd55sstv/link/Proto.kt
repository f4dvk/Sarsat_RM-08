package fr.f4dvk.rd55sstv.link

/**
 * Protocole de transfert d'image vers le RD-55 Pro, tel que le poste le
 * parle (platform/drivers/BT/btlink_RD55.h dans le depot du firmware, et
 * l'outil de reference tools/rd55_btsend.py).
 *
 * Trame, dans les deux sens :  A5  type  seq  len  donnees[len]  crc_haut  crc_bas
 * crc = CRC-16/CCITT (XMODEM : polynome 0x1021, depart 0) de type, seq, len
 * et des donnees. Le poste repond a chaque trame valide par type | 0x80 et le
 * meme seq. Les nombres sont en petit-boutiste.
 */
object Proto {
    const val SOF = 0xA5
    const val HELLO = 1
    const val BEGIN = 2
    const val DATA = 3
    const val END = 4
    const val ABORT = 5

    // messages APRS : le poste garde toute la machine (envois, relances,
    // controle des ack) ; l'application n'est qu'une facade
    const val MSGSTATE = 0x10
    const val MSGSEND = 0x11
    const val RPTSEND = 0x12
    const val SARSEND = 0x13
    const val MSGRX = 0x14
    const val STNRX = 0x15
    // L'appli interroge le poste (POLL) ; le poste répond avec le prochain
    // élément (état, station, message) ou un POLL vide. Les réponses sont
    // livrées de façon fiable, contrairement aux notifications spontanées que
    // le module jette au repos.
    const val POLL = 0x16
    const val TRAFFIC = 0x17   // une ligne de trafic APRS décodé (chronologique)

    // Télécommande avec visualisation : le poste décode et encode tout,
    // l'appli reflète son écran et le pilote (btlink_RD55.h du firmware).
    const val DECRX = 0x18     // une entrée du journal des décodeurs (declog)
    const val IMGINFO = 0x19   // l'image SSTV en cours de réception : état
    const val IMGREAD = 0x1A   // une ligne de l'image (RGB332, 160 octets)
    const val SSTVTX = 0x1B    // émettre la photo stockée (mode, FF = stop)
    const val MODESET = 0x1C   // basculer le poste de mode (écran compris)
    const val SPEED = 0x1D     // RM-08 : vitesse série du module (0 = 9600, 2 = 115200, FF = lire)
    const val PANEL = 0x1E     // RM-08 : ce que montre son écran principal (3 emplacements de VFO)
    const val VFOSEL = 0x1F    // RM-08 : VFO en service (0..2)
    const val CHLIST = 0x20    // canaux mémoire : nombre, résultat du dernier changement
    const val CHREAD = 0x21    // lire un canal (position)
    const val CHWRITE = 0x22   // écrire un canal (position, FFFF = nouveau)
    const val CHDEL = 0x23     // supprimer un canal
    const val TIMESET = 0x24   // RM-08 : l'heure du téléphone (UTC), pour les satellites
    const val HFREAD = 0x25    // RM-08 : récepteur HF, messages FT8 et texte CW / RTTY
    const val PTT = 0x27       // RM-08 : alternat de l'appli (1 = émission, répété ; 0 = relâché)
    const val AUDIO = 0x29     // RM-08, poste -> appli : son reçu (prédicteur 2, index 1, 160 octets ADPCM IMA 8 kHz)
    const val POSSET = 0x26    // la position du téléphone, pour les postes sans GPS (16 octets)

    /**
     * POSSET : latitude et longitude en millionièmes de degré (signées),
     * altitude en mètres (signée, 0x7FFF inconnue), vitesse en dixièmes de
     * km/h, route en degrés (0xFFFF inconnue), précision en mètres.
     */
    fun position(lat: Double, lon: Double, altM: Int?, speedKmh: Double?, course: Int?, accuracyM: Int): ByteArray {
        val b = ByteArray(16)
        fun w(at: Int, v: Int, n: Int) { for (i in 0 until n) b[at + i] = (v shr (8 * i)).toByte() }
        w(0, Math.round(lat * 1e6).toInt(), 4)
        w(4, Math.round(lon * 1e6).toInt(), 4)
        w(8, altM?.coerceIn(-1000, 30000) ?: 0x7FFF, 2)
        w(10, ((speedKmh ?: 0.0) * 10).toInt().coerceIn(0, 0xFFFF), 2)
        w(12, course?.let { ((it % 360) + 360) % 360 } ?: 0xFFFF, 2)
        w(14, accuracyM.coerceIn(0, 0xFFFF), 2)
        return b
    }

    const val FORMAT_LOGO = 0
    const val FORMAT_JPEG = 1
    /** UV-5R Mini : 128 x 128 RGB565, octet bas d'abord, 32768 octets (le poste n'a pas la mémoire d'un JPEG). */
    const val FORMAT_RGB565 = 3
    /** RM-08 : le patch SSB du SI4732 au lieu d'une image (même BEGIN / DATA / END). */
    const val FORMAT_SSB = 0x53
    /** RM-08 : la table des satellites (éléments et fréquences). */
    const val FORMAT_SAT = 0x4B

    const val OK = 0
    const val REFUSED = 1
    const val FLASH = 2
    const val CHECKSUM = 3
    const val BADREQ = 4
    const val BUSY = 5

    /**
     * Le module Bluetooth perd les ecritures de 240 octets et plus. Une trame
     * de donnees fait 202 octets au plus et tient dans une seule ecriture,
     * taille eprouvee par les transferts depuis un PC.
     */
    const val MAX_WRITE = 202

    fun statusText(status: Int): String = when (status) {
        OK -> "terminé"
        REFUSED -> "refusé : la zone image du poste contient d'autres données"
        FLASH -> "erreur d'écriture dans la mémoire du poste"
        CHECKSUM -> "l'image n'est pas arrivée intacte"
        BADREQ -> "demande refusée par le poste"
        BUSY -> "le poste est en train d'émettre une image"
        else -> "réponse inconnue ($status)"
    }

    /** Les mêmes réponses, pour l'envoi du patch SSB. */
    fun ssbStatusText(status: Int): String = when (status) {
        REFUSED -> "refusé : la zone du patch dans la mémoire du poste contient d'autres données"
        CHECKSUM -> "le patch n'est pas arrivé intact dans le poste"
        BUSY -> "le poste est en train de charger le patch : quittez l'écran HF et recommencez"
        else -> statusText(status)
    }

    /** Les mêmes réponses, pour l'envoi de la table des satellites. */
    fun satStatusText(status: Int): String = when (status) {
        REFUSED -> "refusé : la zone des satellites dans la mémoire du poste contient d'autres données"
        CHECKSUM -> "la table n'est pas arrivée intacte dans le poste"
        BADREQ -> "table refusée par le poste (firmware trop ancien ?)"
        else -> statusText(status)
    }

    fun crc16(data: ByteArray, from: Int = 0, to: Int = data.size, start: Int = 0): Int {
        var crc = start
        for (i in from until to) {
            crc = crc xor ((data[i].toInt() and 0xFF) shl 8)
            repeat(8) {
                crc = if (crc and 0x8000 != 0) ((crc shl 1) xor 0x1021) and 0xFFFF else (crc shl 1) and 0xFFFF
            }
        }
        return crc
    }

    /**
     * Somme de controle de l'image stockee : on part de 0 ; pour chaque bloc
     * de 64 octets (le dernier peut etre plus court), CRC des deux octets de
     * la valeur courante, poids fort d'abord, suivis du bloc.
     */
    fun pictureCrc(data: ByteArray): Int {
        var sum = 0
        val block = ByteArray(66)
        var o = 0
        while (o < data.size) {
            val n = minOf(64, data.size - o)
            block[0] = (sum shr 8).toByte()
            block[1] = sum.toByte()
            System.arraycopy(data, o, block, 2, n)
            sum = crc16(block, 0, n + 2)
            o += n
        }
        return sum
    }

    fun frame(type: Int, seq: Int, payload: ByteArray = ByteArray(0)): ByteArray {
        require(payload.size <= 196)
        val out = ByteArray(payload.size + 6)
        out[0] = SOF.toByte()
        out[1] = type.toByte()
        out[2] = seq.toByte()
        out[3] = payload.size.toByte()
        System.arraycopy(payload, 0, out, 4, payload.size)
        val crc = crc16(out, 1, 4 + payload.size)
        out[4 + payload.size] = (crc shr 8).toByte()
        out[5 + payload.size] = crc.toByte()
        return out
    }

    fun le32(v: Int): ByteArray =
        byteArrayOf(v.toByte(), (v shr 8).toByte(), (v shr 16).toByte(), (v shr 24).toByte())

    fun readLe32(b: ByteArray, at: Int): Int =
        (b[at].toInt() and 0xFF) or ((b[at + 1].toInt() and 0xFF) shl 8) or
            ((b[at + 2].toInt() and 0xFF) shl 16) or ((b[at + 3].toInt() and 0xFF) shl 24)

    fun beginPayload(format: Int, length: Int, crc: Int): ByteArray =
        byteArrayOf(format.toByte()) + le32(length) + byteArrayOf(crc.toByte(), (crc shr 8).toByte())
}

/** Une reponse du poste. */
class Reply(val type: Int, val seq: Int, val payload: ByteArray)

/**
 * Reassemble les reponses du poste a partir des morceaux que le Bluetooth
 * livre : une reponse peut arriver coupee en deux, ou collee a la suivante.
 */
class ReplyParser {
    private var buf = ByteArray(0)

    fun feed(chunk: ByteArray): List<Reply> {
        buf += chunk
        val out = ArrayList<Reply>()
        var i = 0
        while (i < buf.size) {
            if ((buf[i].toInt() and 0xFF) != Proto.SOF) { i++; continue }
            if (buf.size - i < 4) break
            // un octet de type hors protocole = pas un début de trame : on se
            // resynchronise tout de suite au lieu d'attendre une longueur fantôme
            val t = buf[i + 1].toInt() and 0x7F
            if (t !in Proto.HELLO..Proto.ABORT && t !in Proto.MSGSTATE..Proto.AUDIO) { i++; continue }
            val n = buf[i + 3].toInt() and 0xFF
            if (n > 168) { i++; continue }              // IMGREAD 161, DECRX ≤ 160
            if (buf.size - i < n + 6) break
            val crc = Proto.crc16(buf, i + 1, i + 4 + n)
            val got = ((buf[i + 4 + n].toInt() and 0xFF) shl 8) or (buf[i + 5 + n].toInt() and 0xFF)
            if (crc == got) {
                out += Reply(buf[i + 1].toInt() and 0xFF, buf[i + 2].toInt() and 0xFF,
                    buf.copyOfRange(i + 4, i + 4 + n))
                i += n + 6
            } else i++
        }
        buf = buf.copyOfRange(i, buf.size)
        return out
    }
}
