package fr.f4dvk.rd55sstv.link

import kotlinx.coroutines.channels.ReceiveChannel
import kotlinx.coroutines.withTimeoutOrNull

/** Ce qu'il faut pour parler au poste : ecrire des octets, lire ce qu'il renvoie. */
interface Transport {
    /** Envoie les octets ; rend la main quand ils sont partis. */
    suspend fun write(bytes: ByteArray)

    /** Morceaux recus du poste, dans l'ordre. */
    val incoming: ReceiveChannel<ByteArray>
}

/** Ce que le poste annonce a la connexion. */
data class RadioInfo(
    val version: Int,
    val maxData: Int,
    val room: Int,
    val hasPicture: Boolean,
    val format: Int,
    val length: Int,
)

class TransferException(message: String) : Exception(message)

/**
 * Envoi d'une image, comme tools/rd55_btsend.py : BEGIN (le poste efface la
 * place), les blocs DATA, puis END (le poste verifie l'image entiere).
 *
 * Les blocs sont envoyes en avance sur leurs accuses de reception, quelques-uns
 * a la fois : attendre chacun divise le debit par deux. Le poste ne les prend
 * que dans l'ordre ; s'il annonce une autre position, ou ne dit plus rien, on
 * repart de la derniere position qu'il a confirmee.
 */
class Transfer(
    private val link: Transport,
    private val window: Int = 4,
    /** Delais, en ms : reponse a BEGIN et END (le poste efface, puis relit tout), silence, bloc perdu. */
    private val slowMs: Long = 30_000,
    private val silenceMs: Long = 2_000,
    private val lostMs: Long = 500,
) {
    private val parser = ReplyParser()
    private val pending = ArrayDeque<Reply>()
    private var seq = 0

    /** Blocs renvoyes pendant le dernier transfert. */
    var resent = 0
        private set

    private suspend fun nextReply(timeoutMs: Long): Reply? {
        if (pending.isNotEmpty()) return pending.removeFirst()
        val deadline = System.nanoTime() + timeoutMs * 1_000_000
        while (true) {
            val left = (deadline - System.nanoTime()) / 1_000_000
            if (left <= 0) return null
            val chunk = withTimeoutOrNull(left) { link.incoming.receiveCatching().getOrNull() } ?: return null
            pending += parser.feed(chunk)
            if (pending.isNotEmpty()) return pending.removeFirst()
        }
    }

    /** Envoie une trame jusqu'a recevoir sa reponse. */
    private suspend fun ask(type: Int, payload: ByteArray = ByteArray(0), timeoutMs: Long = 1500, tries: Int = 6): ByteArray {
        seq = (seq + 1) and 0xFF
        val frame = Proto.frame(type, seq, payload)
        repeat(tries) {
            link.write(frame)
            val deadline = System.nanoTime() + timeoutMs * 1_000_000
            while (true) {
                val left = (deadline - System.nanoTime()) / 1_000_000
                if (left <= 0) break
                val r = nextReply(left) ?: break
                if (r.type == (type or 0x80) && r.seq == seq) return r.payload
            }
        }
        throw TransferException("Le poste ne répond pas. Vérifiez que BT est sur ON (Modes → SSTV → BT).")
    }

    /** Annonce au poste l'abandon du transfert (sinon il reste « actif »). */
    suspend fun abort() {
        runCatching { link.write(Proto.frame(Proto.ABORT, (seq + 1) and 0xFF)) }
    }

    suspend fun hello(): RadioInfo {
        val p = ask(Proto.HELLO)
        if (p.size < 12) throw TransferException("Réponse du poste incomplète.")
        return RadioInfo(
            version = p[0].toInt() and 0xFF,
            maxData = p[1].toInt() and 0xFF,
            room = Proto.readLe32(p, 2),
            hasPicture = p[6].toInt() != 0,
            format = p[7].toInt() and 0xFF,
            length = Proto.readLe32(p, 8),
        )
    }

    /**
     * Envoie l'image. [onProgress] recoit le nombre d'octets confirmes par le
     * poste. Leve [TransferException] avec la raison en cas d'echec.
     */
    suspend fun send(data: ByteArray, format: Int, info: RadioInfo,
                     statusText: (Int) -> String = Proto::statusText, onProgress: (Int) -> Unit) {
        if (data.isEmpty()) throw TransferException("Image vide.")
        if (data.size > info.room)
            throw TransferException("Image trop grande : ${data.size / 1024} Ko pour ${info.room / 1024} Ko dans le poste.")
        val maxData = info.maxData.coerceIn(16, 192)
        resent = 0

        var st = ask(Proto.BEGIN, Proto.beginPayload(format, data.size, Proto.pictureCrc(data)),
            timeoutMs = slowMs, tries = 2)[0].toInt()
        if (st != Proto.OK) throw TransferException(statusText(st).replaceFirstChar { it.uppercase() } + ".")

        var acked = 0
        var sent = 0
        var last = System.nanoTime()
        var silences = 0
        while (acked < data.size) {
            while (sent < data.size && sent - acked < window * maxData) {
                val n = minOf(maxData, data.size - sent)
                seq = (seq + 1) and 0xFF
                link.write(Proto.frame(Proto.DATA, seq, Proto.le32(sent) + data.copyOfRange(sent, sent + n)))
                sent += n
            }
            val r = nextReply(200)
            val now = System.nanoTime()
            if (r == null) {
                if (now - last > silenceMs * 1_000_000) {       // silence : on repart de ce qui est sur
                    if (++silences > 8) throw TransferException("La liaison avec le poste est coupée.")
                    sent = acked
                    last = now
                    resent++
                }
                continue
            }
            if (r.type != (Proto.DATA or 0x80) || r.payload.size < 5) continue
            st = r.payload[0].toInt() and 0xFF
            val next = Proto.readLe32(r.payload, 1)
            if (st != Proto.OK && st != Proto.BADREQ)
                throw TransferException(statusText(st).replaceFirstChar { it.uppercase() } + ".")
            if (next > acked) {
                acked = next
                last = now
                silences = 0
                onProgress(acked)
            } else if (st == Proto.BADREQ && sent > next && now - last > lostMs * 1_000_000) {
                sent = next                             // un bloc s'est perdu en route
                last = now
                resent++
            }
        }
        pending.clear()

        st = ask(Proto.END, timeoutMs = slowMs, tries = 2)[0].toInt()
        if (st != Proto.OK) throw TransferException(statusText(st).replaceFirstChar { it.uppercase() } + ".")
    }
}
