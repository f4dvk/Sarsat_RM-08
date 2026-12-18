package fr.f4dvk.rd55sstv.link

import android.annotation.SuppressLint
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothGatt
import android.bluetooth.BluetoothGattCallback
import android.bluetooth.BluetoothGattCharacteristic
import android.bluetooth.BluetoothGattDescriptor
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothProfile
import android.bluetooth.BluetoothStatusCodes
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.Context
import android.os.Build
import android.os.ParcelUuid
import kotlinx.coroutines.CompletableDeferred
import kotlinx.coroutines.channels.Channel
import kotlinx.coroutines.delay
import kotlinx.coroutines.withTimeoutOrNull
import java.util.UUID

/** Le poste qu'on cherche, quand plusieurs sont allumés. */
enum class RadioChoice(val label: String) {
    ANY("Premier poste trouvé"),
    RD55("RD-55 Pro"),
    RM08("RM-08"),
    MINI("UV-5R Mini / autre");

    companion object {
        /**
         * Le poste derrière une annonce Bluetooth, d'après son nom : le module
         * du RD-55 s'appelle « WX_UART2BLE », celui du RM-08 « walkie-talkie » ;
         * l'UV-5R Mini annonce le service de la liaison sous son propre nom.
         */
        fun of(name: String?, raw: String): RadioChoice = when {
            name == BleTransport.NAME || raw.contains(BleTransport.NAME) -> RD55
            name.equals(BleTransport.NAME_RM08, ignoreCase = true) ||
                raw.contains(BleTransport.NAME_RM08, ignoreCase = true) -> RM08
            else -> MINI
        }
    }
}

/**
 * Liaison Bluetooth basse consommation avec le module du RD-55 Pro : un pont
 * serie (« WX_UART2BLE »), service FFE0, caracteristique FFE1 : ce qu'on y
 * ecrit sort sur le port serie du poste, ce que le poste envoie y est notifie.
 *
 * Les autorisations Bluetooth sont demandees par l'ecran avant tout appel.
 */
@SuppressLint("MissingPermission")
class BleTransport(private val context: Context) : Transport {
    companion object {
        const val NAME = "WX_UART2BLE"
        const val NAME_RM08 = "walkie-talkie"
        val SERVICE: UUID = UUID.fromString("0000ffe0-0000-1000-8000-00805f9b34fb")
        val DATA: UUID = UUID.fromString("0000ffe1-0000-1000-8000-00805f9b34fb")
        val CCCD: UUID = UUID.fromString("00002902-0000-1000-8000-00805f9b34fb")
        /** Commande du module du RM-08 (absente de celui du RD-55). */
        val CONTROL: UUID = UUID.fromString("0000ff31-0000-1000-8000-00805f9b34fb")
    }

    override val incoming = Channel<ByteArray>(Channel.UNLIMITED)

    /** Redemande l'intervalle de connexion court (les téléphones le relâchent). */
    fun boost() {
        runCatching { gatt?.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH) }
    }

    private var gatt: BluetoothGatt? = null
    private var char: BluetoothGattCharacteristic? = null
    var chunk = 20
        private set
    private var written: CompletableDeferred<Boolean>? = null
    @Volatile private var closed = false

    /** Intervalle de connexion court demande au telephone : c'est lui qui limite le debit. */
    var mtu = 23
        private set

    private val adapter get() =
        (context.getSystemService(Context.BLUETOOTH_SERVICE) as BluetoothManager).adapter

    val bluetoothOn: Boolean get() = adapter?.isEnabled == true

    /** Appareils Bluetooth vus par la derniere recherche, et son echec eventuel (code Android). */
    var seen = 0
        private set
    var scanError = 0
        private set

    /** Avant Android 12, une recherche ne rend rien si la position du telephone est coupee. */
    val locationNeeded: Boolean get() {
        if (Build.VERSION.SDK_INT >= 31) return false
        val lm = context.getSystemService(Context.LOCATION_SERVICE) as android.location.LocationManager
        return !androidx.core.location.LocationManagerCompat.isLocationEnabled(lm)
    }

    /** Postes vus par la derniere recherche qui n'etaient pas le modele demande. */
    var others = 0

    /** Le modèle du poste trouvé, d'après son annonce. */
    var kind = RadioChoice.ANY
        private set

    /**
     * Cherche le poste ; null s'il n'est pas vu dans le temps donne. Avec
     * [want], seul un poste de ce modele est pris (les autres sont comptes).
     */
    suspend fun find(timeoutMs: Long = 15_000, want: RadioChoice = RadioChoice.ANY): BluetoothDevice? {
        val scanner = adapter?.bluetoothLeScanner ?: return null
        val found = CompletableDeferred<BluetoothDevice>()
        val addresses = HashSet<String>()
        val skipped = HashSet<String>()
        seen = 0; scanError = 0; others = 0
        val cb = object : ScanCallback() {
            override fun onScanResult(callbackType: Int, result: ScanResult) {
                synchronized(addresses) { addresses.add(result.device.address); seen = addresses.size }
                val name = result.scanRecord?.deviceName ?: runCatching { result.device.name }.getOrNull()
                val uuids = result.scanRecord?.serviceUuids ?: emptyList<ParcelUuid>()
                // par son nom (le module le repete dans ses donnees constructeur),
                // ou par son service
                val raw = result.scanRecord?.bytes?.let { String(it, Charsets.ISO_8859_1) } ?: ""
                if (name == NAME || raw.contains(NAME) || name.equals(NAME_RM08, ignoreCase = true) ||
                    uuids.contains(ParcelUuid(SERVICE))) {
                    if (want == RadioChoice.ANY || RadioChoice.of(name, raw) == want) {
                        if (!found.isCompleted) kind = RadioChoice.of(name, raw)
                        found.complete(result.device)
                    }
                    else synchronized(addresses) { skipped.add(result.device.address); others = skipped.size }
                }
            }
            override fun onScanFailed(errorCode: Int) { scanError = errorCode }
        }
        val settings = ScanSettings.Builder().setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY).build()
        scanner.startScan(null, settings, cb)
        return try {
            withTimeoutOrNull(timeoutMs) { found.await() }
        } finally {
            runCatching { scanner.stopScan(cb) }
        }
    }

    // Evenements de la mise en liaison : "lie", "coupe", "services", "mtu", "notif", avec le code Android
    private var events = Channel<Pair<String, Int>>(Channel.UNLIMITED)
    @Volatile private var established = false

    private val callback = object : BluetoothGattCallback() {
        override fun onConnectionStateChange(g: BluetoothGatt, status: Int, newState: Int) {
            if (newState == BluetoothProfile.STATE_CONNECTED) {
                events.trySend("lie" to status)
            } else if (newState == BluetoothProfile.STATE_DISCONNECTED) {
                events.trySend("coupe" to status)
                if (established) {
                    closed = true
                    written?.complete(false)
                    incoming.close()
                }
            }
        }

        override fun onMtuChanged(g: BluetoothGatt, m: Int, status: Int) {
            if (status == BluetoothGatt.GATT_SUCCESS) mtu = m
            events.trySend("mtu" to status)
        }

        override fun onServicesDiscovered(g: BluetoothGatt, status: Int) {
            events.trySend("services" to status)
        }

        override fun onDescriptorWrite(g: BluetoothGatt, d: BluetoothGattDescriptor, status: Int) {
            events.trySend("notif" to status)
        }

        override fun onCharacteristicWrite(g: BluetoothGatt, c: BluetoothGattCharacteristic, status: Int) {
            written?.complete(status == BluetoothGatt.GATT_SUCCESS)
        }

        // Android 13 et plus
        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic, value: ByteArray) {
            incoming.trySend(value)
        }

        // avant Android 13
        @Deprecated("Deprecated in Java")
        override fun onCharacteristicChanged(g: BluetoothGatt, c: BluetoothGattCharacteristic) {
            if (Build.VERSION.SDK_INT < 33) @Suppress("DEPRECATION") c.value?.let { incoming.trySend(it.copyOf()) }
        }
    }

    /** Attend l'evenement [what] : son code, null si rien dans le temps, -1 si la liaison est tombee. */
    private suspend fun await(what: String, ms: Long): Int? = withTimeoutOrNull(ms) {
        while (true) {
            val (k, code) = events.receive()
            if (k == what) return@withTimeoutOrNull code
            if (k == "coupe") { lastDrop = code; return@withTimeoutOrNull -1 }
        }
        @Suppress("UNREACHABLE_CODE") null
    }
    private var lastDrop = 0

    /**
     * Se connecte et prepare la liaison, etape par etape ; leve
     * [TransferException] avec l'etape qui a manque. Les telephones ratent
     * souvent la premiere connexion (code 133) : trois essais.
     */
    suspend fun connect(first: BluetoothDevice, again: (suspend () -> BluetoothDevice?)? = null) {
        var g: BluetoothGatt? = null
        var why = ""
        var device = first
        for (attempt in 1..3) {
            events = Channel(Channel.UNLIMITED)
            g = device.connectGatt(context, false, callback, BluetoothDevice.TRANSPORT_LE)
            gatt = g
            val r = await("lie", 6_000)
            if (r != null && r != -1) break
            why = if (r == null) "pas de réponse" else "code $lastDrop"
            runCatching { g?.disconnect() }; runCatching { g?.close() }
            g = null; gatt = null
            delay(700)
            // un poste qui vient de redémarrer peut s'annoncer sous une autre
            // adresse (UV-5R Mini) : on le recherche au lieu d'insister sur
            // l'ancienne (45 s pour revenir, 1.2.4)
            if (attempt < 3 && again != null) device = again() ?: device
        }
        val link = g ?: throw TransferException("Connexion Bluetooth au poste impossible ($why).")
        fun fail(step: String, r: Int?): Nothing {
            close()
            throw TransferException(
                if (r == -1) "La liaison Bluetooth s'est coupée ($step, code $lastDrop)."
                else "Le poste ne répond pas ($step${if (r == null) "" else ", code $r"}).")
        }

        delay(600)          // certains telephones perdent une demande faite trop tot
        var r: Int? = null
        for (attempt in 1..2) {
            if (!link.discoverServices()) { delay(500); continue }
            r = await("services", 8_000)
            if (r == BluetoothGatt.GATT_SUCCESS || r == -1) break
        }
        if (r != BluetoothGatt.GATT_SUCCESS) fail("lecture des services", r)
        val c = link.getService(SERVICE)?.getCharacteristic(DATA)
        if (c == null) { close(); throw TransferException("Ce n'est pas le module du poste.") }
        char = c

        // de grands paquets : une trame du protocole tient dans une seule ecriture.
        // Sans reponse, on continue avec de petits paquets.
        if (link.requestMtu(247) && await("mtu", 4_000) == -1) fail("taille des paquets", -1)
        // le module perd les ecritures de 240 octets et plus
        chunk = minOf(mtu - 3, Proto.MAX_WRITE).coerceAtLeast(20)
        link.requestConnectionPriority(BluetoothGatt.CONNECTION_PRIORITY_HIGH)

        link.setCharacteristicNotification(c, true)
        val d = c.getDescriptor(CCCD)
        if (d != null) {
            val on = BluetoothGattDescriptor.ENABLE_NOTIFICATION_VALUE
            r = null
            for (attempt in 1..3) {
                val started = if (Build.VERSION.SDK_INT >= 33) link.writeDescriptor(d, on) == BluetoothStatusCodes.SUCCESS
                else { @Suppress("DEPRECATION") d.value = on; @Suppress("DEPRECATION") link.writeDescriptor(d) }
                if (!started) { delay(400); continue }
                r = await("notif", 4_000)
                if (r == BluetoothGatt.GATT_SUCCESS || r == -1) break
            }
            if (r != BluetoothGatt.GATT_SUCCESS) fail("notifications", r)
        }
        established = true
        delay(300)          // le temps que l'intervalle de connexion court soit en place
        runCatching { speedUp(link) }
    }

    /** Vrai quand le module du poste a ete passe a 115200 bauds (RM-08). */
    var fast = false
        private set

    /**
     * RM-08 : son module demarre a 9600 bauds cote poste. On demande au
     * poste de passer a 115200 (trame SPEED), puis au module (20 octets sur
     * sa caracteristique de commande : 3F 3F 3F 3F, le selecteur de vitesse,
     * 15 valeurs de 0 a 98 -- il repond une cle sur FFE1, qu'on ignore). Un
     * poste qui ne connait pas SPEED, ou un module sans cette caracteristique
     * (RD-55), reste comme il est. Si le poste ne repond plus apres le
     * changement, le module est remis a 9600 : le poste y revient de lui-meme.
     */
    private suspend fun speedUp(link: BluetoothGatt) {
        val ctl = link.getService(SERVICE)?.getCharacteristic(CONTROL) ?: return
        val parser = ReplyParser()
        var seq = 0x40

        suspend fun ask(sel: Int): Int? {
            seq = (seq + 1) and 0xFF
            while (incoming.tryReceive().isSuccess) { /* ce qui trainait */ }
            write(Proto.frame(Proto.SPEED, seq, byteArrayOf(sel.toByte())))
            return withTimeoutOrNull(700) {
                while (true) {
                    val chunk = incoming.receiveCatching().getOrNull() ?: return@withTimeoutOrNull null
                    for (r in parser.feed(chunk))
                        if (r.type == (Proto.SPEED or 0x80) && r.seq == seq && r.payload.size >= 2)
                            return@withTimeoutOrNull r.payload[1].toInt() and 0xFF
                }
                @Suppress("UNREACHABLE_CODE") null
            }
        }

        suspend fun module(sel: Int): Boolean {
            val v = ByteArray(20) { i -> if (i < 4) 0x3F else if (i == 4) sel.toByte() else (0..98).random().toByte() }
            val done = CompletableDeferred<Boolean>()
            written = done
            val started = if (Build.VERSION.SDK_INT >= 33) {
                link.writeCharacteristic(ctl, v, BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT) ==
                    BluetoothStatusCodes.SUCCESS
            } else {
                @Suppress("DEPRECATION") run {
                    ctl.writeType = BluetoothGattCharacteristic.WRITE_TYPE_DEFAULT
                    ctl.value = v
                    link.writeCharacteristic(ctl)
                }
            }
            val ok = started && withTimeoutOrNull(3_000) { done.await() } == true
            delay(250)      // le module change de vitesse, et repond sa cle
            return ok
        }

        (ask(2) ?: ask(2)) ?: return            // le poste ne connait pas SPEED : 9600
        if (module(2) && (ask(0xFF) ?: ask(0xFF)) == 2) { fast = true; return }
        module(0)                               // retour : le poste suit de lui-meme
        delay(1500)
    }

    // une trame entière à la fois : plusieurs émetteurs (interrogation, alternat,
    // voix) écrivent en même temps, leurs morceaux ne doivent pas se mêler
    private val writing = kotlinx.coroutines.sync.Mutex()

    override suspend fun write(bytes: ByteArray) = writing.lock().let { try { writeOne(bytes) } finally { writing.unlock() } }

    private suspend fun writeOne(bytes: ByteArray) {
        val g = gatt ?: throw TransferException("Liaison Bluetooth fermée.")
        val c = char ?: throw TransferException("Liaison Bluetooth fermée.")
        var o = 0
        while (o < bytes.size) {
            if (closed) throw TransferException("La liaison Bluetooth s'est coupée.")
            val part = bytes.copyOfRange(o, minOf(o + chunk, bytes.size))
            // une ecriture a la fois : la suivante part quand le telephone a pris celle-ci
            var tries = 0
            while (true) {
                val done = CompletableDeferred<Boolean>()
                written = done
                val started = if (Build.VERSION.SDK_INT >= 33) {
                    g.writeCharacteristic(c, part, BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE) ==
                        BluetoothStatusCodes.SUCCESS
                } else {
                    @Suppress("DEPRECATION") run {
                        c.writeType = BluetoothGattCharacteristic.WRITE_TYPE_NO_RESPONSE
                        c.value = part
                        g.writeCharacteristic(c)
                    }
                }
                if (started && withTimeoutOrNull(3_000) { done.await() } == true) break
                if (closed || ++tries > 20) throw TransferException("Écriture Bluetooth impossible.")
                delay(15)   // file du telephone pleine : on laisse passer un intervalle
            }
            o += part.size
        }
    }

    fun close() {
        closed = true
        runCatching { gatt?.disconnect() }
        runCatching { gatt?.close() }
        gatt = null
        char = null
    }
}
