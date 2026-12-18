package fr.f4dvk.rd55sstv.link

import android.media.AudioAttributes
import android.media.AudioFormat
import android.media.AudioRecord
import android.media.AudioTrack
import android.media.MediaRecorder
import android.annotation.SuppressLint
import kotlin.concurrent.thread

/**
 * Le son du RM-08 par le téléphone. Le poste envoie ce qu'il reçoit sur la
 * liaison de données : des blocs de 40 ms à 8 kHz, compressés (ADPCM IMA,
 * 4 bits par échantillon), chacun avec l'état du décodeur à son début — un
 * bloc perdu ne fausse donc pas les suivants. L'appli les décode et les joue.
 * En émission (alternat de l'appli tenu), le chemin inverse : le micro du
 * téléphone, compressé de la même façon, part vers le poste par [onVoice].
 */
class AudioBridge {
    @Volatile var running = false
        private set
    private var track: AudioTrack? = null

    /** Ouvre la sortie son ; rend un message d'erreur, ou null. */
    fun start(): String? {
        if (running) return null
        val size = AudioTrack.getMinBufferSize(RATE, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT)
            .coerceAtLeast(RATE)                    // une demi-seconde d'avance au plus
        val t = runCatching {
            AudioTrack.Builder()
                .setAudioAttributes(AudioAttributes.Builder().setUsage(AudioAttributes.USAGE_MEDIA)
                    .setContentType(AudioAttributes.CONTENT_TYPE_SPEECH).build())
                .setAudioFormat(AudioFormat.Builder().setSampleRate(RATE)
                    .setEncoding(AudioFormat.ENCODING_PCM_16BIT)
                    .setChannelMask(AudioFormat.CHANNEL_OUT_MONO).build())
                .setBufferSizeInBytes(size).setTransferMode(AudioTrack.MODE_STREAM).build()
        }.getOrNull() ?: return "Sortie son du téléphone indisponible."
        runCatching { t.play() }
        track = t
        running = true
        return null
    }

    /** Un bloc du poste : joué sans attendre (ce qui ne tient pas est jeté). */
    fun feed(block: ByteArray) {
        val t = track ?: return
        if (!running) return
        val pcm = decode(block)
        if (pcm.isNotEmpty()) runCatching { t.write(pcm, 0, pcm.size, AudioTrack.WRITE_NON_BLOCKING) }
    }

    /** Où partent les blocs du micro pendant l'émission. */
    @Volatile var onVoice: ((ByteArray) -> Unit)? = null
    @Volatile private var tx = false
    private var mic: Thread? = null

    /** Alternat de l'appli : le micro du téléphone tant qu'il est tenu, que l'écoute soit ouverte ou non. */
    fun transmit(on: Boolean) {
        if (on == tx) return
        tx = on
        if (on) mic = thread(name = "rm08-micro") { record() }
        else { mic?.join(500); mic = null }
    }

    @SuppressLint("MissingPermission")
    private fun record() {
        val size = AudioRecord.getMinBufferSize(RATE, AudioFormat.CHANNEL_IN_MONO, AudioFormat.ENCODING_PCM_16BIT)
            .coerceAtLeast(4 * BLOCK)
        val rec = runCatching {
            AudioRecord(MediaRecorder.AudioSource.VOICE_COMMUNICATION, RATE, AudioFormat.CHANNEL_IN_MONO,
                AudioFormat.ENCODING_PCM_16BIT, size)
        }.getOrNull()
        if (rec == null || rec.state != AudioRecord.STATE_INITIALIZED) { rec?.release(); return }
        val enc = Encoder()
        val band = VoiceBand()
        val buf = ShortArray(BLOCK)
        runCatching {
            rec.startRecording()
            while (tx) {
                var n = 0
                while (n < BLOCK) { val r = rec.read(buf, n, BLOCK - n); if (r <= 0) return@runCatching; n += r }
                band.run(buf)
                onVoice?.invoke(enc.block(buf))
            }
        }
        runCatching { rec.stop() }
        rec.release()
    }

    fun stop() {
        running = false
        track?.let { runCatching { it.stop() }; it.release() }
        track = null
    }

    companion object {
        const val RATE = 8000
        const val BLOCK = 320                       // 40 ms

        /**
         * Bande téléphonique d'un émetteur FM : passe-haut 300 Hz et passe-bas
         * 3 kHz (Butterworth, 4e ordre chacun, 8 kHz). Le micro d'un téléphone
         * donne des graves et des aigus qu'un micro de poste ne donne pas : ils
         * mangeraient l'excursion et sortiraient du canal. Entre les deux, la
         * préaccentuation et le limiteur d'un émetteur FM.
         */
        class VoiceBand {
            private class Biquad(val b0: Double, val b1: Double, val b2: Double, val a1: Double, val a2: Double) {
                var z1 = 0.0; var z2 = 0.0
                fun step(x: Double): Double { val y = b0 * x + z1; z1 = b1 * x - a1 * y + z2; z2 = b2 * x - a2 * y; return y }
            }
            private fun section(fc: Double, q: Double, high: Boolean): Biquad {
                val w = 2 * Math.PI * fc / RATE; val cs = Math.cos(w); val al = Math.sin(w) / (2 * q); val a0 = 1 + al
                return if (high) Biquad((1 + cs) / 2 / a0, -(1 + cs) / a0, (1 + cs) / 2 / a0, -2 * cs / a0, (1 - al) / a0)
                else Biquad((1 - cs) / 2 / a0, (1 - cs) / a0, (1 - cs) / 2 / a0, -2 * cs / a0, (1 - al) / a0)
            }
            // 4e ordre = deux cellules, Q 0,5412 et 1,3066
            private val cells = listOf(section(300.0, 0.5412, true), section(300.0, 1.3066, true),
                section(3000.0, 0.5412, false), section(3000.0, 1.3066, false))
            private var last = 0.0
            fun run(pcm: ShortArray) {
                for (i in pcm.indices) {
                    var v = pcm[i].toDouble()
                    v = cells[1].step(cells[0].step(v))
                    // préaccentuation (+6 dB par octave, 0 dB à 1 kHz) : le poste
                    // n'en applique pas sur cette entrée (mesuré plat), les
                    // récepteurs désaccentuent
                    val p = (v - 0.95 * last) / 0.748
                    last = v
                    // gain automatique : les crêtes de la voix amenées près du
                    // plafond (montée immédiate de l'enveloppe, descente en ~1 s),
                    // sans remonter le bruit de fond au-delà de GAIN_MAX
                    val m = Math.abs(p)
                    // dans les silences le gain reste où la voix l'a laissé : sinon
                    // il remonte le bruit de fond, que la compression rend granuleux
                    env = if (m > env) m else if (m > env * HOLD) env * 0.99985 else env
                    val g = (TARGET / env.coerceAtLeast(1.0)).coerceIn(1.0, GAIN_MAX)
                    // limiteur doux : la pleine échelle est le plafond d'excursion
                    v = 32000.0 * Math.tanh(p * g / 32000.0)
                    // passe-bas après le limiteur : ses harmoniques restent dans le canal
                    v = cells[3].step(cells[2].step(v))
                    pcm[i] = v.coerceIn(-32768.0, 32767.0).toInt().toShort()
                }
            }
            private var env = 2000.0
            private companion object { const val TARGET = 90000.0; const val GAIN_MAX = 80.0; const val HOLD = 0.03 }
        }

        /** Compresseur : garde son état d'un bloc au suivant, l'écrit en tête de chacun. */
        class Encoder {
            private var pred = 0
            private var idx = 0
            fun block(pcm: ShortArray): ByteArray {
                val out = ByteArray(3 + pcm.size / 2)
                out[0] = pred.toByte(); out[1] = (pred shr 8).toByte(); out[2] = idx.toByte()
                for (k in pcm.indices) {
                    val st = STEP[idx]
                    var d = pcm[k] - pred
                    var c = 0
                    var vp = st shr 3
                    if (d < 0) { c = 8; d = -d }
                    if (d >= st) { c = c or 4; d -= st; vp += st }
                    if (d >= (st shr 1)) { c = c or 2; d -= st shr 1; vp += st shr 1 }
                    if (d >= (st shr 2)) { c = c or 1; vp += st shr 2 }
                    pred = (if (c and 8 != 0) pred - vp else pred + vp).coerceIn(-32768, 32767)
                    idx = (idx + INDEX[c and 7]).coerceIn(0, 88)
                    val at = 3 + k / 2
                    out[at] = if (k and 1 == 0) c.toByte() else (out[at].toInt() or (c shl 4)).toByte()
                }
                return out
            }
        }
        private val STEP = intArrayOf(7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41,
            45, 50, 55, 60, 66, 73, 80, 88, 97, 107, 118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337,
            371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878,
            2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484, 7132, 7845, 8630,
            9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767)
        private val INDEX = intArrayOf(-1, -1, -1, -1, 2, 4, 6, 8)

        /** Bloc AUDIO (prédicteur 2 octets, index, puis quartets, le bas d'abord) -> échantillons. */
        fun decode(block: ByteArray): ShortArray {
            if (block.size < 4) return ShortArray(0)
            var pred = ((block[0].toInt() and 0xFF) or (block[1].toInt() shl 8)).toShort().toInt()
            var idx = (block[2].toInt() and 0xFF).coerceIn(0, 88)
            val out = ShortArray((block.size - 3) * 2)
            var n = 0
            for (i in 3 until block.size) {
                val b = block[i].toInt() and 0xFF
                for (c in intArrayOf(b and 15, b shr 4)) {
                    val st = STEP[idx]
                    var d = st shr 3
                    if (c and 4 != 0) d += st
                    if (c and 2 != 0) d += st shr 1
                    if (c and 1 != 0) d += st shr 2
                    pred = (if (c and 8 != 0) pred - d else pred + d).coerceIn(-32768, 32767)
                    idx = (idx + INDEX[c and 7]).coerceIn(0, 88)
                    out[n++] = pred.toShort()
                }
            }
            return out
        }
    }
}
