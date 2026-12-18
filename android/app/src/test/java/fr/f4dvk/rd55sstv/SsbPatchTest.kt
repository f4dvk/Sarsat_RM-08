package fr.f4dvk.rd55sstv

import fr.f4dvk.rd55sstv.link.SsbPatch
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assume.assumeTrue
import org.junit.Test
import java.io.File
import java.security.MessageDigest

/**
 * Recherche du patch SSB dans un firmware d'origine. Le vrai patch n'est pas
 * dans le dépôt : on en fabrique un faux (même forme), placé dans une image
 * chiffrée comme un .binX (tools/rm08/rm08_binx.py --skip). Le vrai fichier
 * Radtel n'est essayé que si son chemin est donné :
 * RM08_STOCK_BINX=/chemin/du/fichier.binX.
 */
class SsbPatchTest {
    private val len = 2_000

    private fun sha(b: ByteArray) = MessageDigest.getInstance("SHA-256").digest(b)
        .joinToString("") { "%02x".format(it.toInt() and 0xFF) }

    /** Un faux patch : lignes de 8 octets, 0x15 en tête de la première, puis 0x15 / 0x16. */
    private val patch = ByteArray(len) { i ->
        when {
            i % 8 != 0 -> ((i * 37 + 11) and 0xFF).toByte()
            i == 0 || i % 256 == 0 -> 0x15
            else -> 0x16
        }
    }

    private fun image(): ByteArray {
        val img = ByteArray(40_000) { ((it * 13 + (it shr 9)) and 0xFF).toByte() }
        System.arraycopy(patch, 0, img, 23_456, len)
        return img
    }

    /** Le .binX de l'image (le XOR est sa propre réciproque). */
    private fun binx(img: ByteArray): ByteArray = SsbPatch.binxImage(img)

    @Test fun fromImage() {
        assertArrayEquals(patch, SsbPatch.extract(image(), len, sha(patch)))
    }

    @Test fun fromBinx() {
        val f = binx(image())
        assertNull(SsbPatch.extract(f.copyOf(0x800), len, sha(patch)))
        assertArrayEquals(image(), SsbPatch.binxImage(f))
        assertArrayEquals(patch, SsbPatch.extract(f, len, sha(patch)))
    }

    @Test fun wrongFingerprint() {
        assertNull(SsbPatch.extract(binx(image()), len, "00".repeat(32)))
    }

    @Test fun stockFirmware() {
        val path = System.getenv("RM08_STOCK_BINX")
        assumeTrue(path != null && File(path).isFile)
        val p = SsbPatch.extract(File(path!!).readBytes())
        assertEquals(SsbPatch.LEN, p?.size)
        assertEquals(SsbPatch.SHA256, sha(p!!))
    }
}
