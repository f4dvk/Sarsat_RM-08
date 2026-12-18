package fr.f4dvk.rd55sstv

import fr.f4dvk.rd55sstv.link.HfParse
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.ByteArrayOutputStream

/** HFREAD (btlink_RD55.h) et les locators FT8. */
class HfTest {
    private fun le32(o: ByteArrayOutputStream, v: Long) { for (i in 0 until 4) o.write(((v shr (8 * i)) and 0xFF).toInt()) }

    /** Une réponse comme hfPayload() du firmware la construit. */
    private fun reply(msgs: List<Triple<Long, Int, String>>, first: Long, newest: Long,
                      text: String, txtStart: Long, txtTotal: Long, status: String): ByteArray {
        val o = ByteArrayOutputStream()
        o.write(1 or (1 shl 1) or (2 shl 4))         // ouvert, FT8, horloge GPS
        o.write(4)                                   // USB
        le32(o, 14_074_000)
        le32(o, newest); le32(o, first)
        o.write(msgs.size)
        le32(o, txtTotal); le32(o, txtStart)
        o.write(text.length)
        o.write(status.length); o.write(status.toByteArray())
        for ((sod, snr, t) in msgs) {
            le32(o, sod); o.write(snr and 0xFF); o.write(3); o.write(1234 and 0xFF); o.write(1234 shr 8)
            o.write(t.length); o.write(t.toByteArray())
        }
        o.write(text.toByteArray())
        return o.toByteArray()
    }

    @Test fun parseReply() {
        val p = reply(listOf(Triple(45_015L, -12, "CQ F4DVK JN18"), Triple(0xFFFFFFFFL, 5, "F4ABC F4DVK RR73")),
            first = 7, newest = 9, text = "CQ TEST", txtStart = 100, txtTotal = 107, status = "")
        val r = HfParse.reply(p, now = 1)!!
        assertTrue(r.open); assertEquals(1, r.dec); assertEquals(2, r.clock); assertEquals(4, r.mode)
        assertEquals(14_074_000L, r.hz); assertEquals(9L, r.ft8Newest)
        assertEquals(2, r.ft8.size)
        assertEquals(7L, r.ft8[0].seq); assertEquals(8L, r.ft8[1].seq)
        assertEquals(45_015L, r.ft8[0].sod); assertEquals(-1L, r.ft8[1].sod)
        assertEquals(-12, r.ft8[0].snr); assertEquals(3, r.ft8[0].dt); assertEquals(1234, r.ft8[0].hz)
        assertEquals("CQ F4DVK JN18", r.ft8[0].text)
        assertEquals("CQ TEST", r.text); assertEquals(100L, r.txtStart); assertEquals(107L, r.txtTotal)
        // tronquée : refusée
        assertNull(HfParse.reply(p.copyOf(p.size - 3)))
    }

    /** FT4 (5) et APRS 300 Bd (6) : les décodeurs ajoutés le 2026-12-09. */
    @Test fun newDecoders() {
        val p = reply(emptyList(), first = 0, newest = 0, text = "F4DVK-9> !4807.12N/00211.34E>\n",
            txtStart = 0, txtTotal = 30, status = "APRS 300 Bd  1600/1800 Hz  1 trame")
        p[0] = (1 or (6 shl 1)).toByte()
        val a = HfParse.reply(p, now = 1)!!
        assertEquals(6, a.dec)
        assertEquals("APRS 300 Bd  1600/1800 Hz  1 trame", a.status)
        assertEquals("F4DVK-9> !4807.12N/00211.34E>\n", a.text)
        p[0] = (1 or (5 shl 1) or (2 shl 4)).toByte()
        val b = HfParse.reply(p, now = 1)!!
        assertEquals(5, b.dec); assertEquals(2, b.clock)
        assertEquals("FT4", fr.f4dvk.rd55sstv.link.HfUi(dec = 5).decName)
        assertEquals("APRS 300 Bd", fr.f4dvk.rd55sstv.link.HfUi(dec = 6).decName)
    }

    private fun hex(s: String) = ByteArray(s.length / 2) { s.substring(2 * it, 2 * it + 2).toInt(16).toByte() }

    /** Octets sortis du vrai hfPayload() du firmware (banc PC, 2026-12-07) :
     *  6 messages FT8 dans l'anneau, « CQ CQ DE F4DVK K\nTEST 599 » en CW. */
    @Test fun firmwareReplies() {
        // l'appli n'a rien : les 4 premiers messages, et tout le texte qui tient
        val a = HfParse.reply(hex("030490c0d60006000000010000000419000000000000001900c8af00000000f4010d435120463444564b204a4e3138d7af0000fb0158021045413358595a20463444564b202d3132e6af0000f602bc02104351204458204b3141424320464e3331f5af0000f103200313463444564b2045413358595a2052204a4e3131435120435120444520463444564b204b0a5445535420353939"))!!
        assertTrue(a.open); assertEquals(1, a.dec); assertEquals(4, a.mode); assertEquals(14_074_000L, a.hz)
        assertEquals(6L, a.ft8Newest); assertEquals(listOf(1L, 2L, 3L, 4L), a.ft8.map { it.seq })
        assertEquals("CQ DX K1ABC FN31", a.ft8[2].text); assertEquals(-10, a.ft8[2].snr); assertEquals(700, a.ft8[2].hz)
        assertEquals(45_000L, a.ft8[0].sod)
        assertEquals("CQ CQ DE F4DVK K\nTEST 599", a.text); assertEquals(0L, a.txtStart); assertEquals(25L, a.txtTotal)
        assertEquals("K1ABC" to "FN31", a.ft8[2].grid)
        assertEquals("EA3XYZ" to "JN11", a.ft8[3].grid)
        // l'appli a jusqu'au 3e et 10 caractères : la suite
        val b = HfParse.reply(hex("030490c0d600060000000400000003190000000a0000000f00f5af0000f103200313463444564b2045413358595a2052204a4e313104b00000ec0484031150413341424320463444564b205252373313b00000e705e80313435120504f544120444c31414243204a4f36323444564b204b0a5445535420353939"))!!
        assertEquals(listOf(4L, 5L, 6L), b.ft8.map { it.seq })
        assertNull(b.ft8[1].grid)                                   // RR73
        assertEquals("DL1ABC" to "JO62", b.ft8[2].grid)
        assertEquals(10L, b.txtStart); assertEquals("4DVK K\nTEST 599", b.text)
    }

    @Test fun locators() {
        assertEquals("F4DVK" to "JN18", HfParse.callGrid("CQ F4DVK JN18"))
        assertEquals("F4DVK" to "JN18", HfParse.callGrid("CQ DX F4DVK JN18"))
        assertEquals("F4DVK" to "JN18", HfParse.callGrid("CQ POTA F4DVK JN18"))
        assertEquals("F4DVK" to "JN18", HfParse.callGrid("EA3XYZ F4DVK JN18"))
        assertEquals("F4DVK" to "JN18", HfParse.callGrid("EA3XYZ F4DVK R JN18"))
        assertEquals("PA3ABC" to "JO22", HfParse.callGrid("F4DVK <PA3ABC> JO22"))
        assertNull(HfParse.callGrid("EA3XYZ F4DVK RR73"))
        assertNull(HfParse.callGrid("EA3XYZ F4DVK -12"))
        assertNull(HfParse.callGrid("EA3XYZ F4DVK R-05"))
        assertNull(HfParse.callGrid("EA3XYZ F4DVK 73"))
        assertNull(HfParse.callGrid("TNX 73 GL"))
        assertNull(HfParse.callGrid("CQ JN18"))
    }

    @Test fun gridCentre() {
        val (lat, lon) = HfParse.center("JN18")
        assertEquals(48.5, lat, 1e-9)                // Paris : 48-49° N
        assertEquals(3.0, lon, 1e-9)                 // 2-4° E
        val (la2, lo2) = HfParse.center("FN31")      // nord-est des États-Unis
        assertEquals(41.5, la2, 1e-9)
        assertEquals(-73.0, lo2, 1e-9)
    }
}
