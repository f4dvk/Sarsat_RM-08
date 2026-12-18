package fr.f4dvk.rd55sstv.link

import java.security.MessageDigest

/**
 * Le patch SSB du SI4732 du RM-08, pris dans le firmware Radtel d'origine de
 * l'utilisateur. Il appartient à Silicon Labs : ni l'appli ni le firmware
 * publié ne le contiennent, l'appli le cherche dans le fichier choisi et
 * l'envoie au poste.
 *
 * Le fichier peut être le .binX de mise à jour (V0.15) ou son image
 * déchiffrée. Le patch s'y reconnaît à sa forme (15 832 octets en lignes de
 * 8, chacune commençant par 0x15 ou 0x16, la première par 0x15) et se
 * vérifie par son empreinte SHA-256.
 */
object SsbPatch {
    const val LEN = 15_832
    const val SHA256 = "343076b9e4726056e8db469834f2610e5683095bf19b41674eb5d5bf0fa3dc9f"

    // le .binX (tools/rm08/rm08_binx.py) : à partir de 0x800, par blocs de
    // 168 octets, 56 en clair, 56 XOR "KDHT", 56 XOR "RBGI" (clé indexée par
    // la position modulo 4), sauf 00 et FF et les octets que le XOR rendrait
    // 00 ou FF ; les 10 derniers paquets de 56 octets restent en clair
    private const val ENC_OFF = 0x800
    private const val TAIL = 10 * 56
    private val K1 = "KDHT".toByteArray()
    private val K2 = "RBGI".toByteArray()

    /** Le patch trouvé dans le fichier, ou null. */
    fun extract(file: ByteArray, len: Int = LEN, sha256: String = SHA256): ByteArray? =
        find(file, len, sha256)
            ?: if (file.size > ENC_OFF + len) find(binxImage(file), len, sha256) else null

    /** L'image contenue dans un .binX (le XOR est sa propre réciproque :
     *  la même fonction chiffre une image). */
    fun binxImage(binx: ByteArray): ByteArray {
        val out = binx.copyOf()
        for (i in ENC_OFF until out.size - TAIL) {
            val r = i % 168
            if (r < 56) continue
            val b = out[i].toInt() and 0xFF
            if (b == 0x00 || b == 0xFF) continue
            val x = b xor ((if (r < 112) K1 else K2)[i % 4].toInt() and 0xFF)
            if (x == 0x00 || x == 0xFF) continue
            out[i] = x.toByte()
        }
        return out
    }

    private fun find(img: ByteArray, len: Int, sha256: String): ByteArray? {
        val md = MessageDigest.getInstance("SHA-256")
        var i = 0
        while (i + len <= img.size) {
            if (img[i].toInt() == 0x15 && records(img, i, len)) {
                val p = img.copyOfRange(i, i + len)
                if (hex(md.digest(p)) == sha256) return p
            }
            i++
        }
        return null
    }

    private fun records(b: ByteArray, at: Int, len: Int): Boolean {
        var k = 0
        while (k < len) {
            val c = b[at + k].toInt() and 0xFF
            if (c != 0x15 && c != 0x16) return false
            k += 8
        }
        return true
    }

    private fun hex(d: ByteArray): String = d.joinToString("") { "%02x".format(it.toInt() and 0xFF) }
}
