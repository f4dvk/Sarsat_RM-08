package fr.f4dvk.rd55sstv

import fr.f4dvk.rd55sstv.link.Proto
import fr.f4dvk.rd55sstv.link.ReplyParser
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Test

/** Valeurs de reference calculees par l'outil du firmware, tools/rd55_btsend.py. */
class ProtoTest {
    private fun hex(s: String) = ByteArray(s.length / 2) { s.substring(2 * it, 2 * it + 2).toInt(16).toByte() }
    private val pic = ByteArray(1000) { ((it * 31 + (it shr 7)) and 0xFF).toByte() }

    @Test fun crc() {
        assertEquals(0x31C3, Proto.crc16("123456789".toByteArray()))
    }

    @Test fun pictureChecksum() {
        assertEquals(0xACF9, Proto.pictureCrc(pic))
        assertEquals(0x03F5, Proto.pictureCrc(pic.copyOf(64)))
        assertEquals(0x6C28, Proto.pictureCrc(pic.copyOf(65)))
    }

    @Test fun frames() {
        assertArrayEquals(hex("a5010700aea7"), Proto.frame(Proto.HELLO, 7))
        assertArrayEquals(hex("a5020907011e450100efbefb1a"),
            Proto.frame(Proto.BEGIN, 9, Proto.beginPayload(Proto.FORMAT_JPEG, 83230, 0xBEEF)))
    }

    @Test fun repliesCutAndGlued() {
        val a = Proto.frame(Proto.DATA or 0x80, 3, byteArrayOf(0) + Proto.le32(192))
        val b = Proto.frame(Proto.DATA or 0x80, 4, byteArrayOf(0) + Proto.le32(384))
        val p = ReplyParser()
        assertEquals(0, p.feed(a.copyOf(5)).size)                       // coupee
        val r = p.feed(a.copyOfRange(5, a.size) + b)                    // la fin, collee a la suivante
        assertEquals(2, r.size)
        assertEquals(3, r[0].seq); assertEquals(192, Proto.readLe32(r[0].payload, 1))
        assertEquals(4, r[1].seq); assertEquals(384, Proto.readLe32(r[1].payload, 1))
    }

    @Test fun damagedReplyDropped() {
        val a = Proto.frame(Proto.END or 0x80, 5, byteArrayOf(0))
        val bad = a.copyOf().also { it[4] = 1 }
        val p = ReplyParser()
        assertEquals(0, p.feed(byteArrayOf(0x12, 0xA5.toByte(), 0x00) + bad).size)
        val r = p.feed(a)
        assertEquals(1, r.size); assertEquals(Proto.END or 0x80, r[0].type)
    }

    /** L'accusé de la position (POSSET, le dernier type) n'était pas reconnu : 1.2.0 à 1.2.3. */
    @Test fun positionAckParsed() {
        val r = ReplyParser().feed(Proto.frame(Proto.POSSET or 0x80, 2, byteArrayOf(0)))
        assertEquals(1, r.size); assertEquals(Proto.POSSET or 0x80, r[0].type)
    }
}
