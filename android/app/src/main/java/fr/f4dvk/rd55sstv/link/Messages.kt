package fr.f4dvk.rd55sstv.link

import android.content.Context
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.selects.select
import kotlinx.coroutines.withTimeoutOrNull
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch

/** Etat de la machine a messages du poste (rtx/aprsmsg.h). */
data class AckState(
    val state: Int = 0,          // 0 rien, 1 en attente d'ack, 2 ack recu, 3 sans ack
    val kind: Int = 0,           // 0 report 121, 1 balise 406, 2 message libre
    val seq: Int = 0,
    val tries: Int = 0,
    val to: String = "",
) {
    val label: String get() = when (state) {
        1 -> "n°%02d envoyé %d/3 → %s, attente d'ack".format(seq, tries, to)
        2 -> "n°%02d ACQUITTÉ par %s".format(seq, to)
        3 -> "n°%02d sans ack (%s)".format(seq, to)
        else -> "rien d'envoyé"
    }
}

/** Un message APRS reçu par le poste, adressé à son indicatif. */
data class RxMsg(val src: String, val no: String, val text: String, val at: Long)

/** Une station APRS entendue par le poste, pour la carte. */
data class Station(
    val src: String,
    val hasPos: Boolean,
    val lat: Double,
    val lon: Double,
    val symTable: Char,
    val symCode: Char,
    val course: Int,        // -1 : absent
    val speed: Int,         // km/h, -1 : absent
    val alt: Int?,          // m
    val distM: Long?,       // depuis le poste
    val brg: Int?,
    val via: String,
    val text: String,
    val at: Long,
    val frames: Int = 1,
    val telemetry: String = "",   // dernière trame de télémétrie (T#…) de la station
)

sealed interface LinkState {
    data object Off : LinkState
    data object Searching : LinkState
    data object Connected : LinkState
    data class Lost(val reason: String) : LinkState
}

/** État du poste, porté par la réponse de POLL vide (télécommande). */
data class RadioStatus(
    val freqHz: Long = 0,
    val rssi: Int = 0,            // dBm
    val kind: Int = 0xFF,         // décodeur en cours (enum decoderKind), FF = FM
    val decoderOn: Boolean = false,
    val sstvTx: Boolean = false,  // émission SSTV sur l'antenne
    val sstvState: Int = 0,       // enum sstvSendState
    val sstvPct: Int = 0,
    val rxMode: Int = 0xFF,       // canal FM : b0-1 FM/DISC/AM, b4 narrow ; FF sinon
    val model: Int = 1,           // 1 = RD-55 Pro, 2 = poste à trois VFO, 3 = UV-5R Mini, 4 = RM-08 (deux VFO)
    val ssb: Int = -1,            // RM-08, patch SSB : 0 absent, 1 en mémoire, 2 dans le firmware ; -1 firmware ancien
    val sats: Int = -1,           // RM-08, satellites dans le poste ; -1 firmware sans satellites
    val satMade: Long = 0,        // date de cette table (s UTC), celle que l'appli lui a donnée
    val hf: Int = -1,             // RM-08 : b7 écran HF ouvert, b0-2 son décodeur (1 FT8, 2 SSTV, 3 CW, 4 RTTY) ; -1 firmware sans HFREAD
    val at: Long = 0,             // dernière mise à jour (périmé si vieux)
) {
    val hfOpen: Boolean get() = hf >= 0 && (hf and 0x80) != 0

    /** Nom du poste connecté, pour le titre de l'appli. */
    val modelName: String get() = when (model) { 4 -> "RM-08"; 2 -> "MultiRX"; 3 -> "UV-5R Mini"; else -> "RD-55" }

    /** Nombre de VFO à l'écran du poste : deux sur le RM-08. */
    val vfoCount: Int get() = if (model == 4) 2 else 3

    /** Le RM-08 ne mesure pas sa tension d'alimentation au-delà de 12 V : non affichée. */
    val hasVbat: Boolean get() = model != 4

    /** Un RM-08 a répondu sur cette liaison : ses onglets propres (Canaux,
     *  Satellites, HF) s'affichent. Remis à zéro quand on coupe la liaison. */
    val isRm08: Boolean get() = at != 0L && (model == 2 || model == 4)

    val modulation: Int get() = rxMode and 0x03      // 0 FM, 1 DISC, 2 AM
    val narrow: Boolean get() = (rxMode and 0x10) != 0

    companion object {
        val KINDS = arrayOf("SARSAT", "APRS", "POCSAG", "SONDE", "SSTV", "ISM", "MARINE", "ACARS",
            "FT8", "CW", "RTTY", "FT4", "APRS HF")
        /** Les modes que la télécommande sait choisir (MODESET) : FT8, CW, RTTY,
         *  FT4 et APRS HF sont ceux de l'écran HF du poste, choisis sur le poste. */
        val SWITCHABLE: List<String> = KINDS.take(8)
        fun kindName(k: Int): String = KINDS.getOrNull(k) ?: if (k == 0xFF) "FM" else "?"
    }
}

/** Un VFO de l'écran du RM-08 (trame PANEL). */
data class PanelVfo(
    val rxHz: Long = 0,
    val txOffHz: Int = 0,
    val mode: Int = 0,            // 0 FM, 1 AM, 2 DISC, 3 décodeur
    val memory: Boolean = false,
    val wide: Boolean = false,
    val aprs: Boolean = false,    // VFO tenu sur l'APRS par le second récepteur
    val chan: Int = 0,
    val power: Char = 'L',
    val name: String = "",
)

/** L'écran principal du RM-08 : ses VFO et son état (trame PANEL, trois emplacements). */
data class RadioPanel(
    val active: Int = 0,
    val status: Int = 0,          // 0 veille, 1 réception, 2 émission
    val dual: Boolean = false,
    val sql: Int = 0,
    val vbat: Int = 0,            // mV
    val charge: Int = 0,          // %
    val rssi: Int = 0,
    val stepHz: Long = 0,
    val vfo: List<PanelVfo> = emptyList(),
    val at: Long = 0,
)

/**
 * Un canal mémoire du poste (btlink_RD55.h) : 34 octets sur le lien, suivis de
 * la position de la station (8 octets) quand le firmware la connaît.
 */
data class MemChannel(
    val pos: Int = NEW,           // position dans la liste ; 199 = canal APRS ; NEW = à créer
    val rxHz: Long = 145_500_000,
    val txHz: Long = 145_500_000,
    val powerMw: Int = 1000,      // 1000 bas, 2500 moyen, 5000 haut
    val wide: Boolean = true,     // 25 kHz, sinon 12,5
    val rxOnly: Boolean = false,
    val discri: Boolean = false,
    val am: Boolean = false,
    val mode: Int = 1,            // enum opmode du firmware, 1 = FM
    val rxTone: Int = -1,         // indice dans la table CTCSS, -1 = aucun
    val txTone: Int = -1,
    val rxDcs: Int = 0,
    val txDcs: Int = 0,
    val name: String = "",
    /** Position de la station (relais, aérodrome), gardée par le poste : son locator en vient. */
    val lat: Double? = null,
    val lon: Double? = null,
) {
    val isAprs: Boolean get() = pos == APRS
    val hasPlace: Boolean get() = lat != null && lon != null

    fun wire(): ByteArray {
        val b = ByteArray(WIRE)
        fun w32(at: Int, v: Long) { for (i in 0 until 4) b[at + i] = (v shr (8 * i)).toByte() }
        w32(0, rxHz); w32(4, txHz); w32(8, powerMw.toLong())
        b[12] = ((if (wide) 1 else 0) or (if (rxOnly) 4 else 0) or (if (discri) 8 else 0) or
                 (if (am) 16 else 0)).toByte()
        b[13] = mode.toByte()
        b[14] = (if (rxTone >= 0) 0x80 or rxTone else 0).toByte()
        b[15] = (if (txTone >= 0) 0x80 or txTone else 0).toByte()
        b[16] = rxDcs.toByte(); b[17] = txDcs.toByte()
        val n = name.toByteArray(Charsets.ISO_8859_1)
        System.arraycopy(n, 0, b, 18, minOf(n.size, 16))
        // la position, en millionièmes de degré ; 0x7FFFFFFF = inconnue
        val la = lat; val lo = lon
        w32(34, if (la != null && lo != null) Math.round(la * 1e6) else NOPOS)
        w32(38, if (la != null && lo != null) Math.round(lo * 1e6) else NOPOS)
        return b
    }

    companion object {
        const val NEW = 0xFFFF
        const val APRS = 199
        const val WIRE = 42
        private const val NOPOS = 0x7FFFFFFFL
        /** Table CTCSS du firmware, en dixièmes de Hz. */
        val CTCSS = intArrayOf(670, 693, 719, 744, 770, 797, 825, 854, 885, 915, 948, 974, 1000, 1035,
            1072, 1109, 1148, 1188, 1230, 1273, 1318, 1365, 1413, 1462, 1514, 1567,
            1598, 1622, 1655, 1679, 1713, 1738, 1773, 1799, 1835, 1862, 1899, 1928,
            1966, 1995, 2035, 2065, 2107, 2181, 2257, 2291, 2336, 2418, 2503, 2541)

        fun parse(pos: Int, p: ByteArray, at: Int): MemChannel {
            fun u8(a: Int) = p[at + a].toInt() and 0xFF
            fun u32(a: Int) = u8(a).toLong() or (u8(a + 1).toLong() shl 8) or
                (u8(a + 2).toLong() shl 16) or (u8(a + 3).toLong() shl 24)
            val fl = u8(12)
            fun tone(v: Int) = if (v and 0x80 != 0 && (v and 0x7F) < CTCSS.size) v and 0x7F else -1
            // un firmware d'avant le locator s'arrête à 34 octets
            val la = if (p.size >= at + WIRE) u32(34).toInt() else NOPOS.toInt()
            val lo = if (p.size >= at + WIRE) u32(38).toInt() else NOPOS.toInt()
            val place = la != NOPOS.toInt() && lo != NOPOS.toInt()
            return MemChannel(pos = pos, rxHz = u32(0), txHz = u32(4), powerMw = u32(8).toInt(),
                wide = fl and 1 != 0, rxOnly = fl and 4 != 0, discri = fl and 8 != 0, am = fl and 16 != 0,
                mode = u8(13), rxTone = tone(u8(14)), txTone = tone(u8(15)),
                rxDcs = u8(16), txDcs = u8(17),
                name = String(p, at + 18, 16, Charsets.ISO_8859_1).substringBefore('\u0000').trim(),
                lat = if (place) la / 1e6 else null, lon = if (place) lo / 1e6 else null)
        }
    }
}

/** La liste des canaux mémoire du poste, telle que l'appli l'a lue. */
data class ChannelList(
    val count: Int = -1,          // -1 : pas encore demandée, ou poste sans cette fonction
    val max: Int = 200,
    val items: Map<Int, MemChannel> = emptyMap(),
    val loading: Boolean = false,
    val note: String = "",
)

/** Une ligne d'une entrée décodée, avec sa couleur declog (DL_*). */
data class DecLine(val color: Int, val text: String)

/** Une entrée du journal des décodeurs du poste (miroir de son écran). */
data class DecEntry(
    val kind: Int,
    val sub: Int,
    val rssi: Int,                // dBm, 0 = inconnu
    val count: Int,               // trames reçues pour cette clé
    val key: Long,
    val hasGeo: Boolean,
    val brg: Int,
    val distM: Long,
    val symTable: Char,
    val symCode: Char,
    val lines: List<DecLine>,
    val at: Long,
)

/** L'image SSTV en cours de réception sur le poste, tirée ligne à ligne. */
data class SstvRx(
    val state: Int = 0,           // 0 rien, 1 réception, 2 complète
    val mode: String = "",
    val srcLine: Int = 0,
    val srcHeight: Int = 0,
    val images: Int = 0,
    val pixels: IntArray? = null, // 160 x 128 ARGB
    val version: Int = 0,         // change à chaque ligne reçue
) {
    override fun equals(other: Any?) = other is SstvRx && other.version == version &&
        other.state == state && other.mode == mode && other.srcLine == srcLine &&
        other.srcHeight == srcHeight && other.images == images
    override fun hashCode() = version * 31 + state
}

data class MsgUi(
    val link: LinkState = LinkState.Off,
    val ack: AckState = AckState(),
    val received: List<RxMsg> = emptyList(),
    val stations: Map<String, Station> = emptyMap(),
    val note: String = "",
    val log: List<String> = emptyList(),       // journal BLE (diagnostic), récent en tête
    val traffic: List<String> = emptyList(),   // trafic APRS entendu (stations/télémétrie/statut), récent en tête
    val status: RadioStatus = RadioStatus(),   // fréquence, RSSI, mode (POLL vide)
    val radio: RadioChoice = RadioChoice.ANY,  // le poste trouvé, d'après son annonce Bluetooth
    val decoded: List<DecEntry> = emptyList(), // miroir du journal des décodeurs, récent en tête
    val sstv: SstvRx = SstvRx(),               // l'image SSTV reçue par le poste
    val panel: RadioPanel = RadioPanel(),      // l'écran du RM-08 (onglet Écran)
    val channels: ChannelList = ChannelList(), // canaux mémoire (onglet Canaux)
    val hf: HfUi = HfUi(),                     // récepteur HF du RM-08 (onglet HF)
    val spots: Map<String, Ft8Spot> = emptyMap(), // stations FT8 à locator (carte)
    val posAck: Long = 0,                      // dernière position du téléphone acceptée par le poste (ms)
)

/**
 * Liaison permanente avec le poste pour les messages APRS : connexion,
 * requête d'état (le poste renvoie où en est l'ack, même après une coupure),
 * puis écoute des trames spontanées (état, messages reçus). Reconnexion
 * automatique tant que la session est demandée.
 */
class MessagesSession(private val context: Context, private val scope: CoroutineScope) {
    private val _state = MutableStateFlow(MsgUi())
    val state: StateFlow<MsgUi> = _state

    /** Appelé à chaque message reçu (pour la notification Android). */
    var onMessage: ((RxMsg) -> Unit)? = null

    private var job: Job? = null
    @Volatile private var link: BleTransport? = null
    @Volatile private var wanted = false

    /** Le modèle de poste à chercher (choisi au bouton Connexion). */
    @Volatile var choice: RadioChoice = RadioChoice.ANY

    /* La position du téléphone pour le poste (POSSET) : la dernière donnée,
     * renvoyée quand elle change (5 s au moins entre deux) et toutes les 30 s. */
    @Volatile private var posData: ByteArray? = null
    @Volatile private var posNew = false
    @Volatile private var posSentAt = 0L

    /** Donne la position à transmettre au poste ; null : ne plus rien envoyer. */
    fun setPosition(p: ByteArray?) {
        if (p != null && posData?.contentEquals(p) == true) return
        posData = p
        posNew = p != null
    }
    @Volatile private var pollFast = false   // interroger vite (station/msg récent)
    @Volatile private var lending = false    // la photo emprunte la liaison : pause du poll
    private var seq = 1

    /* Miroir de l'image SSTV reçue : tirée ligne à ligne (IMGREAD) quand
     * l'écran RX SSTV est visible. Une rangée reste « à lire » tant que sa
     * réponse n'est pas arrivée (le module BLE perd des trames). */
    @Volatile private var imgWatch = false
    private val imgDirty = ArrayDeque<Int>()      // rangées à (re)lire, sous synchronized
    @Volatile private var imgInfoAt = 0L          // dernière IMGINFO reçue
    @Volatile private var imgInfoAsked = 0L
    private var imgLastLines = 0L
    private var imgLastRow = 0
    private var imgLastState = 0
    private var imgPixels: IntArray? = null
    private var imgVersion = 0
    private var reqTick = 0
    /* réveil du poller dès qu'une ligne d'image arrive : la suivante part au
     * rythme des réponses (RTT ~20-60 ms) au lieu du tick fixe — mesuré au
     * banc PC 2026-11-24 : le lien est borné par l'aller-retour BLE, pas par
     * l'UART 115200 ni le MTU ; fenêtre > 2 déborde le tampon du module */
    private val kick = Channel<Unit>(Channel.CONFLATED)

    /* la photo emprunte la liaison établie : demande et fin d'emprunt */
    private val lendCh = Channel<CompletableDeferred<BleTransport>>(1)
    private var lendEnd: CompletableDeferred<Unit>? = null

    /**
     * Prête la liaison connectée au transfert de photo (même connexion,
     * MTU déjà négocié : rien ne coupe) ; null si pas de liaison — le
     * transfert fera alors sa propre connexion.
     */
    suspend fun borrowForTransfer(): BleTransport? {
        if (link == null || _state.value.link != LinkState.Connected) return null
        val ask = CompletableDeferred<BleTransport>()
        if (!lendCh.trySend(ask).isSuccess) return null
        return withTimeoutOrNull(2_000) { ask.await() }
    }

    /** Fin du transfert : la lecture des messages reprend sur la liaison. */
    fun endBorrow() {
        lendEnd?.complete(Unit)
    }

    val active: Boolean get() = wanted

    fun start() {
        if (wanted) return
        wanted = true
        job = scope.launch { loop() }
    }

    fun stop() {
        wanted = false
        job?.cancel()
        job = null
        runCatching { link?.close() }
        link = null
        // le poste n'est plus connu : la prochaine liaison peut être l'autre
        // (RD-55 ou RM-08), son premier POLL le dira
        _state.update { it.copy(link = LinkState.Off, status = RadioStatus(), channels = ChannelList(), posAck = 0) }
    }

    /** Coupe la liaison le temps d'un transfert de photo, puis reprend. */
    fun pause() {
        job?.cancel()
        job = null
        runCatching { link?.close() }
        link = null
        if (wanted) _state.update { it.copy(link = LinkState.Lost("photo en cours")) }
    }

    fun resume() {
        if (wanted && job == null) job = scope.launch { loop() }
    }

    private suspend fun loop() {
        while (wanted) {
            val t = BleTransport(context)
            var poller: Job? = null
            try {
                _state.update { it.copy(link = LinkState.Searching) }
                if (!t.bluetoothOn) throw TransferException("Bluetooth du téléphone éteint")
                val want = choice
                val dev = t.find(want = want) ?: throw TransferException(when {
                    want != RadioChoice.ANY && t.others > 0 ->
                        "${want.label} introuvable (${t.others} autre(s) poste(s) vu(s))"
                    want != RadioChoice.ANY -> "${want.label} introuvable : son Bluetooth est-il allumé ?"
                    else -> "poste introuvable : Service → BT → ON ?"
                })
                t.connect(dev) { t.find(timeoutMs = 6_000, want = want) }
                link = t
                // chunk 202 = MTU négocié à 247 ; chunk 20 = repli MTU 23,
                // l'envoi d'image est alors ~10x plus lent (diagnostic)
                log("connecté au poste (MTU ${t.mtu}, écritures de ${t.chunk} o)")
                _state.update { it.copy(link = LinkState.Connected, note = "", radio = t.kind) }
                // rattrapage : où en est l'ack (le poste a continué sans nous)
                t.write(Proto.frame(Proto.MSGSTATE, nextSeq()))
                // l'heure du téléphone : les satellites en ont besoin sans GPS
                t.write(timeFrame())
                // ce poste sait-il donner ses canaux ? (onglets Canaux et Relais)
                posSentAt = 0
                _state.update { it.copy(channels = ChannelList(), posAck = 0) }
                probeChannels()
                // Interrogation régulière : chaque POLL maintient la liaison
                // active et tire un élément (état / station / message). Plus
                // vite quand ça défile, au ralenti sinon. En pause pendant la
                // photo (elle emprunte la liaison).
                pollFast = false
                poller = scope.launch {
                    var fails = 0
                    while (true) {
                        if (!lending) {
                            val ok = runCatching { t.write(nextRequest()) }.isSuccess
                            if (!ok) { if (++fails % 5 == 1) log("POLL écriture en échec") }
                            else fails = 0
                        }
                        // Cadence : assez rapide pour vider les rafales, assez
                        // douce pour ne pas saturer la file d'écriture du
                        // téléphone (~8/s quand ça défile, ~3/s au repos).
                        // Pendant un tirage d'image, une ligne reçue réveille
                        // tout de suite (rythme = l'aller-retour BLE).
                        val imgBusy = imgWatch && synchronized(imgDirty) { imgDirty.isNotEmpty() }
                        val waitMs = if (pollFast || imgBusy) 120L else 350L
                        withTimeoutOrNull(waitMs) { kick.receive() }
                    }
                }
                val parser = ReplyParser()
                while (true) {
                    val got = select<Any?> {
                        lendCh.onReceive { it }
                        t.incoming.onReceiveCatching { r -> r.getOrNull() }
                    }
                    when (got) {
                        is CompletableDeferred<*> -> {
                            // la photo prend la liaison ; on suspend le poll et
                            // on attend sa fin
                            val done = CompletableDeferred<Unit>()
                            lendEnd = done
                            lending = true
                            @Suppress("UNCHECKED_CAST")
                            (got as CompletableDeferred<BleTransport>).complete(t)
                            done.await()
                            lending = false
                            // la liaison a pu tomber pendant le transfert
                            t.write(Proto.frame(Proto.MSGSTATE, nextSeq()))
                            t.write(timeFrame())
                        }
                        is ByteArray -> for (r in parser.feed(got)) dispatch(r)
                        else -> throw TransferException("liaison coupée")
                    }
                }
            } catch (e: Exception) {
                poller?.cancel()
                lending = false
                if (!wanted) break
                link = null
                runCatching { t.close() }
                log("liaison coupée : ${e.message ?: "?"}")
                _state.update { it.copy(link = LinkState.Lost(e.message ?: "liaison coupée")) }
                delay(5_000)
            }
        }
    }

    private fun nextSeq(): Int { seq = seq % 255 + 1; return seq }

    /** TIMESET : l'heure UTC du téléphone, en secondes. */
    private fun timeFrame(): ByteArray =
        Proto.frame(Proto.TIMESET, nextSeq(), Proto.le32((System.currentTimeMillis() / 1000).toInt()))

    /**
     * La prochaine requête du poller : POLL d'ordinaire ; quand l'écran
     * RX SSTV est visible, l'état de l'image toutes les ~1,5 s et les
     * rangées manquantes entre deux (1 POLL sur 4 est préservé pour que
     * stations, messages et décodeurs continuent d'arriver).
     */
    private fun nextRequest(): ByteArray {
        // Canaux mémoire : la liste (aussi pour savoir quand un changement
        // est appliqué), puis les canaux un par un ; 1 POLL sur 3 est gardé
        chanTick++
        val nowC = System.currentTimeMillis()
        if (chanListWanted && chanGiveUpAt != 0L && nowC > chanGiveUpAt && chanWaitUntil == 0L) {
            // pas de réponse : ce poste ne connaît pas les canaux par la liaison
            chanListWanted = false
            chanGiveUpAt = 0
            _state.update { it.copy(channels = it.channels.copy(loading = false)) }
        }
        posData?.let { p ->
            if (nowC - posSentAt > (if (posNew) 5_000 else 30_000)) {
                posSentAt = nowC
                posNew = false
                return Proto.frame(Proto.POSSET, nextSeq(), p)
            }
        }
        if (chanListWanted && nowC - chanListAsked > 400) {
            chanListAsked = nowC
            return Proto.frame(Proto.CHLIST, nextSeq())
        }
        if (chanTick % 3 != 0) {
            val pos = synchronized(chanQueue) {
                val r = chanQueue.removeFirstOrNull()
                if (r != null) chanQueue.addLast(r)      // retirée à la réponse seulement
                r
            }
            if (pos != null)
                return Proto.frame(Proto.CHREAD, nextSeq(),
                    byteArrayOf(pos.toByte(), (pos shr 8).toByte()))
        }
        if (panelWatch) {
            val now = System.currentTimeMillis()
            if (now - panelAsked > 500) {
                panelAsked = now
                return Proto.frame(Proto.PANEL, nextSeq())
            }
        }
        // Récepteur HF du RM-08 : messages FT8 et texte CW / RTTY, chaque
        // seconde quand son écran est ouvert (ou l'onglet HF visible), aussitôt
        // tant que le poste en a d'autres (1 POLL sur 3 gardé)
        if (hfWatch || _state.value.status.hfOpen) {
            hfTick++
            val now = System.currentTimeMillis()
            if ((hfMore && hfTick % 3 != 0) || now - hfAsked > 1_000) {
                hfAsked = now
                return Proto.frame(Proto.HFREAD, nextSeq(),
                    Proto.le32(ft8Last.toInt()) + Proto.le32(txtPos.toInt()))
            }
        }
        if (imgWatch) {
            reqTick++
            val now = System.currentTimeMillis()
            if (now - maxOf(imgInfoAt, imgInfoAsked) > 1_500) {
                imgInfoAsked = now
                return Proto.frame(Proto.IMGINFO, nextSeq())
            }
            if (reqTick % 4 != 0) {
                val row = synchronized(imgDirty) {
                    val r = imgDirty.removeFirstOrNull()
                    if (r != null) imgDirty.addLast(r)   // retirée à la réponse seulement
                    r
                }
                if (row != null)
                    return Proto.frame(Proto.IMGREAD, nextSeq(), byteArrayOf(row.toByte()))
            }
        }
        return Proto.frame(Proto.POLL, nextSeq())
    }

    /* Canaux mémoire : la liste est relue en entier à la demande et après
     * chaque changement (le poste l'applique un instant après l'avoir pris :
     * son compteur de changements, dans CHLIST, dit quand c'est fait). */
    private val chanQueue = ArrayDeque<Int>()
    @Volatile private var chanListWanted = false
    @Volatile private var chanListAsked = 0L
    @Volatile private var chanSerial = -1         // compteur vu avant le changement en cours
    @Volatile private var chanSeen = -1           // dernier compteur lu dans une CHLIST
    @Volatile private var chanWaitUntil = 0L      // changement en attente jusque-là
    @Volatile private var chanGiveUpAt = 0L       // sans réponse à cette heure : poste sans canaux
    private var chanTick = 0

    /** Relit la liste des canaux du poste. */
    fun refreshChannels() {
        chanWaitUntil = 0
        chanSerial = -1
        chanListAsked = 0
        chanGiveUpAt = System.currentTimeMillis() + 5_000
        chanListWanted = true
        _state.update { it.copy(channels = it.channels.copy(loading = true, note = "")) }
    }

    /** À la connexion : demande la liste sans rien afficher tant que le poste n'a pas répondu. */
    private fun probeChannels() {
        chanWaitUntil = 0
        chanSerial = -1
        chanListAsked = 0
        chanGiveUpAt = System.currentTimeMillis() + 5_000
        chanListWanted = true
    }

    /**
     * Crée plusieurs canaux à la suite (onglet Relais) : chacun attend que le
     * poste ait confirmé le précédent. Rend le nombre de canaux créés.
     */
    suspend fun saveChannels(list: List<MemChannel>, progress: (Int) -> Unit): Int {
        var done = 0
        for (c in list) {
            if (_state.value.link != LinkState.Connected) break
            if (!saveChannel(c)) break
            val until = System.currentTimeMillis() + 8_000
            while (chanWaitUntil != 0L && System.currentTimeMillis() < until) delay(100)
            if (chanWaitUntil != 0L || _state.value.channels.note.isNotEmpty()) break
            progress(++done)
        }
        return done
    }

    private suspend fun changeChannel(type: Int, payload: ByteArray): Boolean {
        chanGiveUpAt = 0
        chanSerial = chanSeen                     // le compteur d'avant ; -1 : inconnu
        chanWaitUntil = System.currentTimeMillis() + 6_000
        chanListAsked = 0
        chanListWanted = true                     // CHLIST jusqu'à voir le compteur bouger
        _state.update { it.copy(channels = it.channels.copy(loading = true, note = "")) }
        return send(type, payload)
    }

    /** Écrit un canal : à sa position, ou à la fin de la liste s'il est nouveau. */
    suspend fun saveChannel(c: MemChannel): Boolean =
        changeChannel(Proto.CHWRITE, byteArrayOf(c.pos.toByte(), (c.pos shr 8).toByte()) + c.wire())

    /** Supprime un canal : les suivants remontent d'un rang. */
    suspend fun deleteChannel(pos: Int): Boolean =
        changeChannel(Proto.CHDEL, byteArrayOf(pos.toByte(), (pos shr 8).toByte()))

    /** L'onglet Écran est visible : demander au poste ce que montre le sien. */
    @Volatile private var panelWatch = false
    @Volatile private var panelAsked = 0L
    fun watchPanel(on: Boolean) { panelWatch = on; panelAsked = 0 }

    /* Récepteur HF : où en est l'appli dans les messages FT8 et le texte du poste */
    @Volatile private var hfWatch = false
    @Volatile private var hfMore = false
    @Volatile private var hfAsked = 0L
    private var hfTick = 0
    @Volatile private var ft8Last = 0L
    private var ft8Uid = 0L                       // numéro des messages dans l'appli (Ft8Msg.uid)
    @Volatile private var txtPos = 0L
    private var txtSynced = false

    /** L'onglet HF est visible : interroger le poste même s'il n'a pas l'écran HF. */
    fun watchHf(on: Boolean) { hfWatch = on; if (on) hfAsked = 0 }

    /** Vide les messages FT8 et le texte reçus (côté appli). */
    fun clearHf() { _state.update { it.copy(hf = it.hf.copy(ft8 = emptyList(), text = "")) } }

    /** Retire de la carte les stations FT8. */
    fun clearSpots() { _state.update { it.copy(spots = emptyMap()) } }

    private fun hfReply(h: HfReply) {
        val now = System.currentTimeMillis()
        // FT8 : une numérotation qui recule = le poste a redémarré
        if (h.ft8Newest < ft8Last) ft8Last = 0
        val fresh = h.ft8.filter { it.seq > ft8Last }.map { it.copy(uid = ++ft8Uid) }
        if (h.ft8.isNotEmpty()) ft8Last = maxOf(ft8Last, h.ft8.last().seq)
        else if (h.ft8First > h.ft8Newest) ft8Last = h.ft8Newest    // effacés dans le poste
        // texte : un total qui recule = redémarrage ; un saut = des caractères perdus
        if (h.txtTotal < txtPos) txtPos = h.txtStart
        var add = ""
        if (txtSynced && h.txtStart > txtPos) add = " … "
        add += h.text
        txtPos = h.txtStart + h.text.length
        txtSynced = true
        hfMore = h.ft8Newest > ft8Last || h.txtTotal > txtPos

        _state.update { st ->
            var spots = st.spots
            for (m in fresh) {
                val (call, grid) = m.grid ?: continue
                val (lat, lon) = HfParse.center(grid)
                val n = (spots[call]?.count ?: 0) + 1
                spots = spots + (call to Ft8Spot(call, grid, lat, lon, m.snr, m.hz, m.text, m.at, n))
            }
            if (spots.size > 600)
                spots = spots.values.sortedByDescending { it.at }.take(500).associateBy { it.call }
            st.copy(spots = spots, hf = st.hf.copy(open = h.open, dec = h.dec, mode = h.mode,
                hz = h.hz, clock = h.clock, status = h.status,
                ft8 = if (fresh.isEmpty()) st.hf.ft8 else (fresh.asReversed() + st.hf.ft8).take(HfUi.FT8_KEEP),
                text = if (add.isEmpty()) st.hf.text else (st.hf.text + add).takeLast(HfUi.TEXT_KEEP),
                at = now))
        }
        if (fresh.isNotEmpty()) log("← FT8 ${fresh.size} message(s)")
    }

    /** Alternat de l'appli (RM-08) : à répéter deux fois par seconde tant
     *  qu'il est tenu, le poste retombe seul 1,5 s après la dernière trame. */
    /** Un bloc de voix du téléphone, pendant l'émission (pas de réponse du poste). */
    suspend fun voice(block: ByteArray): Boolean = send(Proto.AUDIO, block)

    suspend fun ptt(on: Boolean, audio: Boolean = false, voice: Boolean = false): Boolean =
        send(Proto.PTT, byteArrayOf(if (on) 1 else 0, ((if (audio) 1 else 0) or (if (voice) 2 else 0)).toByte()))

    /** VFO en service du RM-08 (0 = A, 1 = B ; 2 réservé), comme sa touche A/B. */
    suspend fun vfoSel(vfo: Int): Boolean = send(Proto.VFOSEL, byteArrayOf(vfo.toByte()))

    /** L'écran RX SSTV est visible : tirer l'image du poste. */
    fun watchImage(on: Boolean) {
        imgWatch = on
        if (on) { imgInfoAt = 0; imgInfoAsked = 0 }
        else synchronized(imgDirty) { imgDirty.clear() }
    }

    /** Bascule le poste de mode (télécommande) : kind = enum decoderKind du
     *  firmware (0 SARSAT … 6 MARINE, 7 ACARS), 0xFF = retour FM ; freqHz 0 = celle
     *  du mode ; rxMode (canal FM seulement) = b0-1 FM/DISC/AM + b4 narrow,
     *  0xFF = inchangé. L'écran du poste suit ; l'état POLL confirme. */
    suspend fun setMode(kind: Int, freqHz: Long = 0, rxMode: Int = 0xFF): Boolean =
        send(Proto.MODESET, byteArrayOf(kind.toByte(),
            freqHz.toByte(), (freqHz shr 8).toByte(),
            (freqHz shr 16).toByte(), (freqHz shr 24).toByte(),
            rxMode.toByte()))

    /** Émet la photo stockée dans le poste (enum sstvMode), 0xFF = stop. */
    suspend fun sstvTx(mode: Int): Boolean = send(Proto.SSTVTX, byteArrayOf(mode.toByte()))
    suspend fun sstvStop(): Boolean = sstvTx(0xFF)

    /** Vide le journal des décodeurs côté appli. */
    fun clearDecoded() { _state.update { it.copy(decoded = emptyList()) } }

    private val logFmt = SimpleDateFormat("HH:mm:ss", Locale.FRANCE)
    /** Ajoute une ligne horodatée au journal (200 lignes gardées, récent en tête). */
    fun log(line: String) {
        val l = "${logFmt.format(Date())}  $line"
        _state.update { it.copy(log = (listOf(l) + it.log).take(200)) }
    }

    /** Ajoute une ligne au trafic APRS (150 lignes, récent en tête). */
    fun traffic(line: String) {
        val l = "${logFmt.format(Date())}  $line"
        _state.update { it.copy(traffic = (listOf(l) + it.traffic).take(150)) }
    }

    private fun frameName(type: Int): String = when (type and 0x7F) {
        Proto.MSGSTATE -> "ETAT"; Proto.MSGRX -> "MSG"; Proto.STNRX -> "STATION"
        Proto.HELLO -> "HELLO"; Proto.MSGSEND -> "ENVOI"; Proto.RPTSEND -> "REPORT"
        Proto.SARSEND -> "SARSAT"; Proto.DECRX -> "DECODE"; Proto.IMGINFO -> "IMGINFO"
        Proto.IMGREAD -> "IMGLIGNE"; Proto.SSTVTX -> "SSTVTX"; Proto.MODESET -> "MODE"
        Proto.HFREAD -> "HF"
        else -> "0x%02X".format(type)
    }

    private fun str(p: ByteArray, from: Int, len: Int): String {
        var n = 0
        while (n < len && from + n < p.size && p[from + n].toInt() != 0) n++
        return String(p, from, n, Charsets.ISO_8859_1).trim()
    }

    /** Où va le son reçu du poste (trames AUDIO), s'il est écouté. */
    @Volatile var onAudio: ((ByteArray) -> Unit)? = null

    private fun dispatch(r: Reply) {
        val type = r.type and 0x7F
        // Son reçu par le poste : droit au haut-parleur du téléphone
        if (type == Proto.AUDIO) { onAudio?.invoke(r.payload); return }
        // Un POLL vide (rien en attente) porte l'état du poste : fréquence,
        // RSSI, mode, émission SSTV. On ralentit, pas de log (trop de bruit).
        if (type == Proto.POLL) {
            if (r.payload.size >= 10) {
                val p = r.payload
                val f = (p[0].toLong() and 0xFF) or ((p[1].toLong() and 0xFF) shl 8) or
                    ((p[2].toLong() and 0xFF) shl 16) or ((p[3].toLong() and 0xFF) shl 24)
                val rs = ((p[4].toInt() and 0xFF) or (p[5].toInt() shl 8))
                val flags = p[7].toInt() and 0xFF
                _state.update { it.copy(status = RadioStatus(
                    freqHz = f, rssi = rs, kind = p[6].toInt() and 0xFF,
                    decoderOn = (flags and 1) != 0, sstvTx = (flags and 2) != 0,
                    sstvState = p[8].toInt() and 0xFF, sstvPct = p[9].toInt() and 0xFF,
                    rxMode = if (p.size >= 11) p[10].toInt() and 0xFF else 0xFF,
                    // l'UV-5R Mini se dit « 1 » (il parle comme un RD-55) : on le
                    // reconnaît à son annonce Bluetooth ; 3 = UV-5R Mini
                    model = (if (p.size >= 12) p[11].toInt() and 0xFF else 1).let { m ->
                        if (m == 1 && it.radio == RadioChoice.MINI) 3 else m },
                    ssb = if (p.size >= 13) p[12].toInt() and 0xFF else -1,
                    sats = if (p.size >= 18) p[13].toInt() and 0xFF else -1,
                    satMade = if (p.size >= 18) ((p[14].toLong() and 0xFF) or ((p[15].toLong() and 0xFF) shl 8) or
                        ((p[16].toLong() and 0xFF) shl 16) or ((p[17].toLong() and 0xFF) shl 24)) else 0,
                    hf = if (p.size >= 19) p[18].toInt() and 0xFF else -1,
                    at = System.currentTimeMillis())) }
            }
            pollFast = false
            return
        }
        // Le poste a pris la position du téléphone
        if (type == Proto.POSSET) {
            if (r.payload.isNotEmpty() && (r.payload[0].toInt() and 0xFF) == Proto.OK)
                _state.update { it.copy(posAck = System.currentTimeMillis()) }
            return
        }
        // Canaux mémoire : nombre, puis résultat et compteur des changements
        if (type == Proto.CHLIST) {
            val p = r.payload
            if (p.size < 6) return
            val n = (p[0].toInt() and 0xFF) or ((p[1].toInt() and 0xFF) shl 8)
            val max = (p[2].toInt() and 0xFF) or ((p[3].toInt() and 0xFF) shl 8)
            val result = p[4].toInt() and 0xFF
            val serial = p[5].toInt() and 0xFF
            val now = System.currentTimeMillis()
            chanSeen = serial
            if (chanWaitUntil != 0L) {
                // un changement est en cours : on attend que le compteur bouge
                // (compteur d'avant inconnu : on laisse une seconde au poste)
                if (chanSerial == -1) {
                    if (now < chanWaitUntil - 5_000) return
                } else if (serial == chanSerial && now < chanWaitUntil) return
                val note = when {
                    chanSerial != -1 && serial == chanSerial -> "Le poste n'a pas confirmé le changement."
                    result != Proto.OK -> "Le poste n'a pas pu enregistrer (mémoire pleine ?)."
                    else -> ""
                }
                chanWaitUntil = 0
                chanSerial = -1
                _state.update { it.copy(channels = it.channels.copy(note = note)) }
            }
            chanListWanted = false
            chanGiveUpAt = 0
            synchronized(chanQueue) {
                chanQueue.clear()
                for (i in 0 until n) chanQueue.addLast(i)
                chanQueue.addLast(MemChannel.APRS)
            }
            _state.update { it.copy(channels = it.channels.copy(count = n, max = max,
                items = emptyMap(), loading = true)) }
            return
        }
        if (type == Proto.CHREAD) {
            val p = r.payload
            if (p.size < 3) return
            val pos = (p[1].toInt() and 0xFF) or ((p[2].toInt() and 0xFF) shl 8)
            val left = synchronized(chanQueue) { chanQueue.remove(pos); chanQueue.size }
            if ((p[0].toInt() and 0xFF) == Proto.OK && p.size >= 3 + 34) {
                val c = MemChannel.parse(pos, p, 3)
                _state.update { it.copy(channels = it.channels.copy(
                    items = it.channels.items + (pos to c), loading = left > 0)) }
            } else _state.update { it.copy(channels = it.channels.copy(loading = left > 0)) }
            return
        }
        // Le récepteur HF du RM-08 : son état, ses messages FT8, son texte
        if (type == Proto.HFREAD) {
            HfParse.reply(r.payload)?.let { hfReply(it) }
            return
        }
        // L'écran du RM-08 : état commun (13 octets) puis trois emplacements de VFO de 25 octets
        if (type == Proto.PANEL) {
            val p = r.payload
            if (p.size < 13 + 3 * 25) return
            fun u8(a: Int) = p[a].toInt() and 0xFF
            fun u16(a: Int) = u8(a) or (u8(a + 1) shl 8)
            fun u32(a: Int) = (u16(a).toLong()) or (u16(a + 2).toLong() shl 16)
            val vfos = (0 until 3).map { i ->
                val o = 13 + i * 25
                val fl = u8(o + 9)
                PanelVfo(rxHz = u32(o), txOffHz = u32(o + 4).toInt(), mode = u8(o + 8),
                    memory = fl and 1 != 0, wide = fl and 2 != 0, aprs = fl and 4 != 0,
                    chan = u16(o + 10), power = u8(o + 12).toChar(),
                    name = String(p, o + 13, 12, Charsets.ISO_8859_1).substringBefore('\u0000').trim())
            }
            _state.update { it.copy(panel = RadioPanel(
                active = u8(0).coerceIn(0, 2), status = u8(1), dual = u8(2) and 1 != 0,
                sql = u8(3), vbat = u16(4), charge = u8(6), rssi = u16(7).toShort().toInt(),
                stepHz = u32(9), vfo = vfos, at = System.currentTimeMillis())) }
            return
        }
        // Une trame vient d'arriver : on interroge plus vite pour vider la file.
        if (type == Proto.STNRX || type == Proto.MSGRX || type == Proto.TRAFFIC ||
            type == Proto.DECRX) pollFast = true

        // Miroir des décodeurs : une entrée du journal du poste (btlink DECRX)
        if (type == Proto.DECRX) {
            if (r.payload.size < 19) return
            val p = r.payload
            fun u16(a: Int) = (p[a].toInt() and 0xFF) or ((p[a + 1].toInt() and 0xFF) shl 8)
            fun u32(a: Int) = (p[a].toLong() and 0xFF) or ((p[a + 1].toLong() and 0xFF) shl 8) or
                ((p[a + 2].toLong() and 0xFF) shl 16) or ((p[a + 3].toLong() and 0xFF) shl 24)
            val n = p[18].toInt() and 0xFF
            var pos = 19
            val lines = ArrayList<DecLine>(n)
            for (i in 0 until n) {
                if (pos + 2 > p.size) break
                val c = p[pos].toInt() and 0xFF
                val l = p[pos + 1].toInt() and 0xFF
                if (pos + 2 + l > p.size) break
                lines += DecLine(c, String(p, pos + 2, l, Charsets.ISO_8859_1))
                pos += 2 + l
            }
            val e = DecEntry(
                kind = p[0].toInt() and 0xFF, sub = p[1].toInt() and 0xFF,
                rssi = p[2].toInt(), count = u16(3), key = u32(5),
                hasGeo = p[9].toInt() != 0, brg = u16(10), distM = u32(12),
                symTable = (p[16].toInt() and 0xFF).toChar(),
                symCode = (p[17].toInt() and 0xFF).toChar(),
                lines = lines, at = System.currentTimeMillis())
            _state.update { st ->
                // le poste répète parfois une entrée (réordonnancements de son
                // historique) : même clé, même compteur, mêmes lignes = doublon
                val dup = st.decoded.take(8).any { d ->
                    d.kind == e.kind && d.key == e.key && d.key != 0L &&
                        d.count == e.count && d.lines == e.lines }
                if (dup) st else {
                    // une clé déjà connue est rafraîchie et remonte en tête
                    val rest = if (e.key != 0L)
                        st.decoded.filterNot { d -> d.kind == e.kind && d.key == e.key }
                    else st.decoded
                    st.copy(decoded = (listOf(e) + rest).take(400))
                }
            }
            log("← DECODE ${RadioStatus.kindName(e.kind)} ${e.lines.firstOrNull()?.text ?: ""}")
            return
        }

        // L'image SSTV du poste : son état, puis ses rangées
        if (type == Proto.IMGINFO) {
            if (r.payload.size < 28) return
            val p = r.payload
            fun u16(a: Int) = (p[a].toInt() and 0xFF) or ((p[a + 1].toInt() and 0xFF) shl 8)
            val stt = p[0].toInt() and 0xFF
            val srcLine = u16(4); val srcHeight = u16(6)
            val lines = (p[8].toLong() and 0xFF) or ((p[9].toLong() and 0xFF) shl 8) or
                ((p[10].toLong() and 0xFF) shl 16) or ((p[11].toLong() and 0xFF) shl 24)
            val images = u16(12)
            val mode = str(p, 14, 14)
            imgInfoAt = System.currentTimeMillis()
            synchronized(imgDirty) {
                if (stt != 0 && imgPixels == null) {       // première vue : tout tirer
                    for (row in 0..127) if (!imgDirty.contains(row)) imgDirty.addLast(row)
                }
                if (lines < imgLastLines) imgLastRow = 0   // nouvelle image commencée
                if (lines != imgLastLines) {
                    val newRow = if (srcHeight > 0)
                        ((srcLine.toLong() * 127L) / srcHeight).toInt().coerceIn(0, 127) else 0
                    for (row in imgLastRow..newRow)
                        if (!imgDirty.contains(row)) imgDirty.addLast(row)
                    imgLastRow = newRow
                    imgLastLines = lines
                }
                if (stt == 2 && imgLastState != 2) {       // finie : une passe complète
                    for (row in 0..127) if (!imgDirty.contains(row)) imgDirty.addLast(row)
                }
                imgLastState = stt
            }
            _state.update { it.copy(sstv = it.sstv.copy(state = stt, mode = mode,
                srcLine = srcLine, srcHeight = srcHeight, images = images,
                pixels = imgPixels, version = imgVersion)) }
            return
        }
        if (type == Proto.IMGREAD) {
            if (r.payload.size >= 1 + 160) {
                val row = r.payload[0].toInt() and 0xFF
                if (row < 128) {
                    val px = imgPixels ?: IntArray(160 * 128).also { imgPixels = it }
                    val o = row * 160
                    for (i in 0 until 160) {               // RGB332 (RRRGGGBB) → ARGB
                        val v = r.payload[1 + i].toInt() and 0xFF
                        val rr = ((v ushr 5) and 7) * 255 / 7
                        val gg = ((v ushr 2) and 7) * 255 / 7
                        val bb = (v and 3) * 255 / 3
                        px[o + i] = (0xFF shl 24) or (rr shl 16) or (gg shl 8) or bb
                    }
                    synchronized(imgDirty) { imgDirty.remove(row) }
                    imgVersion++
                    _state.update { it.copy(sstv = it.sstv.copy(pixels = px, version = imgVersion)) }
                    // d'autres lignes attendent : la prochaine requête part tout de suite
                    if (synchronized(imgDirty) { imgDirty.isNotEmpty() }) kick.trySend(Unit)
                }
            } else synchronized(imgDirty) { imgDirty.clear() }   // rien à lire
            return
        }
        // Trafic APRS décodé (toute trame entendue) : on l'ajoute au flux, et
        // on garantit une entrée Station (le trafic est fiable ; un STNRX perdu
        // ne doit pas faire disparaître la station de la liste). Le STNRX, lui,
        // y ajoutera la position et le symbole pour la carte.
        if (type == Proto.TRAFFIC) {
            val line = String(r.payload, Charsets.ISO_8859_1).trim()
            traffic(line)
            if (!line.contains(">")) {                 // pas un message
                // "src KIND content" : on sépare l'indicatif, le type et le texte
                val parts = line.split(" ", limit = 3)
                val src = parts.getOrNull(0)?.trim() ?: ""
                val kind = parts.getOrNull(1) ?: ""
                val content = parts.getOrNull(2)?.trim() ?: ""
                if (src.isNotEmpty()) {
                    val isTlm = kind == "TLM" || content.startsWith("T#")
                    val now = System.currentTimeMillis()
                    _state.update { st ->
                        val old = st.stations[src]
                        val merged = if (old != null) old.copy(
                            at = now, frames = old.frames + 1,
                            telemetry = if (isTlm && content.isNotBlank()) content else old.telemetry,
                            // le texte vient du Trafic (le STNRX ne le porte plus)
                            text = if (!isTlm && content.isNotBlank()) content else old.text,
                        ) else Station(src, false, 0.0, 0.0, '/', ' ', -1, -1,
                            null, null, null, "", if (isTlm) "" else content, now, 1,
                            telemetry = if (isTlm) content else "")
                        st.copy(stations = st.stations + (src to merged))
                    }
                }
            }
            return
        }
        val who = if (type == Proto.STNRX || type == Proto.MSGRX) str(r.payload, 0, 10) else ""
        val sym = if (type == Proto.STNRX && r.payload.size > 19)
            "  sym=${(r.payload[18].toInt() and 0xFF).toChar()}${(r.payload[19].toInt() and 0xFF).toChar()}" else ""
        log("← ${frameName(type)} seq=${r.seq} ${r.payload.size}o${if (who.isNotEmpty()) "  $who" else ""}$sym")
        when (type) {
            Proto.MSGSTATE -> if (r.payload.size >= 14) {
                val a = AckState(
                    state = r.payload[0].toInt() and 0xFF,
                    kind = r.payload[1].toInt() and 0xFF,
                    seq = r.payload[2].toInt() and 0xFF,
                    tries = r.payload[3].toInt() and 0xFF,
                    to = str(r.payload, 4, 10),
                )
                _state.update { it.copy(ack = a) }
            }
            Proto.MSGRX -> if (r.payload.size >= 18) {
                val m = RxMsg(
                    src = str(r.payload, 0, 10),
                    no = str(r.payload, 10, 8),
                    text = str(r.payload, 18, r.payload.size - 18),
                    at = System.currentTimeMillis(),
                )
                // une répétition du même message (réessais de l'expéditeur
                // tant que l'ack ne lui est pas parvenu) : ni nouvelle
                // carte, ni nouvelle notification
                val dup = _state.value.received.any {
                    it.src == m.src && it.text == m.text &&
                        (if (m.no.isNotEmpty()) it.no == m.no
                         else m.at - it.at < 120_000)
                }
                if (!dup) {
                    _state.update { it.copy(received = (listOf(m) + it.received).take(50)) }
                    onMessage?.invoke(m)
                }
            }
            Proto.STNRX -> if (r.payload.size >= 35) {
                val p = r.payload
                fun i32(at: Int) = (p[at].toInt() and 0xFF) or
                    ((p[at + 1].toInt() and 0xFF) shl 8) or
                    ((p[at + 2].toInt() and 0xFF) shl 16) or
                    ((p[at + 3].toInt()) shl 24)
                fun i16(at: Int) = ((p[at].toInt() and 0xFF) or
                    ((p[at + 1].toInt()) shl 8)).toShort().toInt()
                val src = str(p, 0, 10)
                if (src.isNotEmpty()) {
                    val alt = i32(24)
                    // octet 60 (ancien firmware : absent) = position présente
                    val hasPos = if (p.size > 60) p[60].toInt() != 0
                                 else (i32(10) != 0 || i32(14) != 0)
                    val old = _state.value.stations[src]
                    // STNRX = géométrie seule ; le texte/la télémétrie viennent
                    // du Trafic (on les garde). Une trame sans position ne doit
                    // pas écraser la position déjà connue.
                    val stn = if (!hasPos && old != null && old.hasPos) {
                        old.copy(
                            via = str(p, 35, 25).ifBlank { old.via },
                            at = System.currentTimeMillis(),
                            // le STNRX ne compte pas les trames (le Trafic le fait) :
                            // la géométrie est émise 2× par le poste pour fiabiliser
                            frames = old.frames,
                        )
                    } else Station(
                        src = src,
                        hasPos = hasPos,
                        lat = i32(10) / 1e5,
                        lon = i32(14) / 1e5,
                        symTable = (p[18].toInt() and 0xFF).toChar(),
                        symCode = (p[19].toInt() and 0xFF).toChar(),
                        course = i16(20),
                        speed = i16(22),
                        alt = if (alt == Int.MIN_VALUE) null else alt,
                        distM = if (p[34].toInt() != 0) (i32(28).toLong() and 0xFFFFFFFFL) else null,
                        brg = if (p[34].toInt() != 0)
                            ((p[32].toInt() and 0xFF) or ((p[33].toInt() and 0xFF) shl 8)) else null,
                        via = str(p, 35, 25),
                        text = old?.text ?: "",
                        at = System.currentTimeMillis(),
                        // le Trafic est l'unique compteur de trames (STNRX émis 2×)
                        frames = old?.frames ?: 0,
                        telemetry = old?.telemetry ?: "",
                    )
                    _state.update { it.copy(stations = it.stations + (src to stn)) }
                }
            }
            Proto.MSGSEND, Proto.RPTSEND, Proto.SARSEND -> if (r.payload.isNotEmpty()) {
                val ok = (r.payload[0].toInt() and 0xFF) == Proto.OK
                _state.update {
                    it.copy(note = if (ok) "" else
                        "le poste a refusé l'envoi : indicatif (Call) réglé ? mode FM ?")
                }
            }
            Proto.SSTVTX -> if (r.payload.isNotEmpty()) {
                _state.update { it.copy(note = when (r.payload[0].toInt() and 0xFF) {
                    Proto.OK -> ""
                    Proto.REFUSED -> "pas de photo dans le poste : envoyez-en une (onglet Photo)"
                    Proto.BUSY -> "le poste émet déjà une image"
                    else -> "émission SSTV refusée par le poste"
                }) }
            }
            Proto.MODESET -> if (r.payload.isNotEmpty()) {
                val ok = (r.payload[0].toInt() and 0xFF) == Proto.OK
                if (!ok) _state.update { it.copy(note = "changement de mode refusé par le poste") }
            }
        }
    }

    private suspend fun send(type: Int, payload: ByteArray): Boolean {
        val t = link ?: return false
        return runCatching { t.write(Proto.frame(type, nextSeq(), payload)) }.isSuccess
    }

    /** Message libre : destinataire (9 caractères au plus) et texte (67, norme APRS). */
    suspend fun sendMessage(to: String, text: String): Boolean {
        val p = ByteArray(10 + text.length.coerceAtMost(67))
        val tb = to.uppercase().toByteArray(Charsets.ISO_8859_1)
        System.arraycopy(tb, 0, p, 0, tb.size.coerceAtMost(9))
        val xb = text.toByteArray(Charsets.ISO_8859_1)
        System.arraycopy(xb, 0, p, 10, xb.size.coerceAtMost(67))
        return send(Proto.MSGSEND, p)
    }

    /** Report 121 MHz : signal 0-9 (0 = balise pas entendue), cap 0-359. */
    suspend fun sendReport(sig: Int, dir: Int): Boolean {
        val d = if (sig == 0) 0xFFFF else dir.coerceIn(0, 359)
        return send(Proto.RPTSEND, byteArrayOf(sig.coerceIn(0, 9).toByte(),
            d.toByte(), (d shr 8).toByte()))
    }

    /** Report de la dernière balise 406 décodée par le poste. */
    suspend fun sendSarsat(): Boolean = send(Proto.SARSEND, ByteArray(0))

    /** Retire un message reçu de la liste (l'appui sur sa croix). */
    fun removeReceived(m: RxMsg) {
        _state.update { it.copy(received = it.received.filter { r -> r !== m }) }
    }

    /** Vide la liste des messages reçus. */
    fun clearReceived() {
        _state.update { it.copy(received = emptyList()) }
    }
}
