package fr.f4dvk.rd55sstv

import fr.f4dvk.rd55sstv.link.Proto
import fr.f4dvk.rd55sstv.link.Transfer
import fr.f4dvk.rd55sstv.link.TransferException
import fr.f4dvk.rd55sstv.link.Transport
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.runBlocking
import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Assert.fail
import org.junit.Test

/**
 * Un poste simule, qui suit platform/drivers/BT/btlink_RD55.c : flux d'octets
 * reassemble en trames, blocs pris dans l'ordre seulement, image verifiee a la
 * fin. Il peut perdre des trames ou des reponses, et couper ses reponses.
 */
private class FakeRadio(
    val room: Int = 126960,
    val dropFrameEvery: Int = 0,
    val dropReplyEvery: Int = 0,
    val refuse: Int = Proto.OK,
    val writeChunk: Int = 202,
) : Transport {
    override val incoming = Channel<ByteArray>(Channel.UNLIMITED)
    private var rx = ByteArray(0)
    private var frames = 0
    private var replies = 0
    var stored: ByteArray? = null
    private var buf = ByteArray(0)
    private var next = 0
    private var crc = 0
    private var format = 0
    private var active = false
    var dataFrames = 0

    override suspend fun write(bytes: ByteArray) {
        // comme le Bluetooth : une trame par ecriture, 202 octets au plus
        assertTrue("ecriture de ${bytes.size} octets", bytes.size <= writeChunk)
        rx += bytes
        while (true) {
            val i = rx.indexOfFirst { (it.toInt() and 0xFF) == Proto.SOF }
            if (i < 0) { rx = ByteArray(0); return }
            rx = rx.copyOfRange(i, rx.size)
            if (rx.size < 4) return
            val n = rx[3].toInt() and 0xFF
            if (rx.size < n + 6) return
            val ok = Proto.crc16(rx, 1, 4 + n) ==
                (((rx[4 + n].toInt() and 0xFF) shl 8) or (rx[5 + n].toInt() and 0xFF))
            val f = rx.copyOf(n + 6)
            rx = rx.copyOfRange(if (ok) n + 6 else 1, rx.size)
            if (ok) handle(f[1].toInt() and 0xFF, f[2].toInt() and 0xFF, f.copyOfRange(4, 4 + n))
        }
    }

    private fun reply(type: Int, seq: Int, payload: ByteArray) {
        replies++
        if (dropReplyEvery != 0 && replies % dropReplyEvery == 0) return
        val f = Proto.frame(type or 0x80, seq, payload)
        incoming.trySend(f.copyOf(3)); incoming.trySend(f.copyOfRange(3, f.size))   // coupee en deux
    }

    private fun handle(type: Int, seq: Int, p: ByteArray) {
        frames++
        if (dropFrameEvery != 0 && frames % dropFrameEvery == 0) return
        when (type) {
            Proto.HELLO -> reply(type, seq, byteArrayOf(1, 192.toByte()) + Proto.le32(room) +
                byteArrayOf(0, 0) + Proto.le32(0))
            Proto.BEGIN -> {
                active = false
                if (refuse != Proto.OK) { reply(type, seq, byteArrayOf(refuse.toByte())); return }
                format = p[0].toInt()
                buf = ByteArray(Proto.readLe32(p, 1))
                crc = (p[5].toInt() and 0xFF) or ((p[6].toInt() and 0xFF) shl 8)
                next = 0; active = true
                reply(type, seq, byteArrayOf(0))
            }
            Proto.DATA -> {
                dataFrames++
                var st = Proto.OK
                val off = Proto.readLe32(p, 0); val n = p.size - 4
                if (!active) st = Proto.BADREQ
                else if (off + n <= next) st = Proto.OK
                else if (off != next) st = Proto.BADREQ
                else { System.arraycopy(p, 4, buf, off, n); next += n }
                reply(type, seq, byteArrayOf(st.toByte()) + Proto.le32(next))
            }
            Proto.END -> {
                val st = if (!active || next != buf.size) Proto.BADREQ
                else if (Proto.pictureCrc(buf) != crc) Proto.CHECKSUM else Proto.OK
                if (st == Proto.OK) stored = buf
                active = false
                reply(type, seq, byteArrayOf(st.toByte()))
            }
        }
    }
}

class TransferTest {
    private val pic = ByteArray(40_000) { ((it * 29 + (it shr 6)) and 0xFF).toByte() }

    @Test fun cleanLink() = runBlocking {
        val radio = FakeRadio()
        val t = Transfer(radio)
        val info = t.hello()
        assertEquals(192, info.maxData); assertEquals(126960, info.room)
        var last = 0
        t.send(pic, Proto.FORMAT_JPEG, info) { assertTrue(it > last); last = it }
        assertArrayEquals(pic, radio.stored)
        assertEquals(pic.size, last)
        assertEquals(0, t.resent)
        assertEquals((pic.size + 191) / 192, radio.dataFrames)      // aucun bloc en double
    }

    @Test fun lostFramesAndReplies() = runBlocking {
        val radio = FakeRadio(dropFrameEvery = 23, dropReplyEvery = 17)
        val t = Transfer(radio, slowMs = 300, silenceMs = 150, lostMs = 30)     // delais courts pour le test
        t.send(pic.copyOf(12_000), Proto.FORMAT_JPEG, t.hello()) {}
        assertArrayEquals(pic.copyOf(12_000), radio.stored)
        assertTrue(t.resent > 0)
    }

    @Test fun tooLargeForTheRadio() = runBlocking {
        val radio = FakeRadio(room = 10_000)
        val t = Transfer(radio)
        try { t.send(pic, Proto.FORMAT_JPEG, t.hello()) {}; fail() } catch (e: TransferException) {
            assertTrue(e.message!!.contains("trop grande"))
        }
        assertEquals(null, radio.stored)
    }

    @Test fun refusedByTheRadio() = runBlocking {
        val radio = FakeRadio(refuse = Proto.BUSY)
        val t = Transfer(radio)
        try { t.send(pic, Proto.FORMAT_JPEG, t.hello()) {}; fail() } catch (e: TransferException) {
            assertTrue(e.message!!.contains("émettre"))
        }
    }
}
