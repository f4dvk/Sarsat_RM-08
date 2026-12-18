package fr.f4dvk.rd55sstv

import android.Manifest
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Checkbox
import androidx.compose.material3.FilterChip
import androidx.compose.material3.FilterChipDefaults
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import fr.f4dvk.rd55sstv.link.LinkState
import fr.f4dvk.rd55sstv.link.MemChannel
import fr.f4dvk.rd55sstv.relais.ChannelStyle
import fr.f4dvk.rd55sstv.relais.Near
import fr.f4dvk.rd55sstv.relais.Relais
import kotlinx.coroutines.launch
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

private val RlPanel = Color(0xFF14233A)
private val RlBlue = Color(0xFF2F7BFF)
private val RlDim = Color(0xFF7F8FA6)
private val RlAmber = Color(0xFFFFB400)
private val RlGreen = Color(0xFF1F7A43)
private val RlRed = Color(0xFFFF6B5E)

@Composable
private fun rlChips() = FilterChipDefaults.filterChipColors(
    selectedContainerColor = RlGreen, selectedLabelColor = Color.White)

private fun rlMhz(hz: Long) = "%.4f".format(Locale.US, hz / 1e6)
private val Cardinal = arrayOf("N", "NE", "E", "SE", "S", "SO", "O", "NO")
private fun cardinal(az: Int) = Cardinal[((az + 22) / 45) % 8]

/** Demande l'autorisation de position puis lance la lecture. */
@Composable
fun rememberPositionStarter(model: MainViewModel): () -> Unit {
    val context = LocalContext.current
    val ask = rememberLauncherForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) { got ->
        if (got.values.any { it }) model.setPosRead(true)
    }
    return {
        if (PhonePosition.allowed(context)) model.setPosRead(true)
        else ask.launch(arrayOf(Manifest.permission.ACCESS_FINE_LOCATION,
            Manifest.permission.ACCESS_COARSE_LOCATION))
    }
}

/**
 * Onglet Relais : la liste des relais autour d'un point (la position du
 * téléphone, ou un locator), téléchargée de hearham.com ; ceux qu'on coche
 * deviennent des canaux mémoire du poste connecté.
 */
@Composable
fun RelaisScreen(model: MainViewModel) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    val repo by model.relais.ui.collectAsStateWithLifecycle()
    val fix by PhonePosition.fix.collectAsStateWithLifecycle()
    val posOn by model.posRead.collectAsStateWithLifecycle()
    val scope = rememberCoroutineScope()
    val startPos = rememberPositionStarter(model)

    var radius by rememberSaveable { mutableIntStateOf(50) }
    var b2m by rememberSaveable { mutableStateOf(true) }
    var b70 by rememberSaveable { mutableStateOf(true) }
    var grid by rememberSaveable { mutableStateOf("") }
    var power by rememberSaveable { mutableIntStateOf(0) }
    var wide by rememberSaveable { mutableStateOf(false) }
    var picked by remember { mutableStateOf(setOf<Int>()) }
    var progress by remember { mutableStateOf<Pair<Int, Int>?>(null) }
    var result by remember { mutableStateOf("") }

    LaunchedEffect(repo.source) { model.relais.load() }
    // un appui sur un relais ouvre son canal pour le corriger avant de le créer
    val edits by model.relais.edits.collectAsStateWithLifecycle()
    var editing by remember { mutableStateOf<fr.f4dvk.rd55sstv.relais.Repeater?>(null) }
    val style = ChannelStyle(intArrayOf(1000, 2500, 5000)[power], wide)
    fun chan(r: fr.f4dvk.rd55sstv.relais.Repeater): MemChannel = edits[r.id] ?: Relais.channel(r, style)
    fun known(r: fr.f4dvk.rd55sstv.relais.Repeater, l: Collection<MemChannel>): Boolean {
        val c = chan(r)
        return l.any { !it.isAprs && it.rxHz == c.rxHz && it.txHz == c.txHz }
    }

    // le centre : le locator saisi s'il est bon, sinon la position du téléphone
    val typed = Relais.fromLocator(grid)
    val center = typed ?: fix?.let { it.lat to it.lon }
    val air = repo.source == fr.f4dvk.rd55sstv.relais.RelaisSource.AVIATION
    val bands = if (air) setOf(2) else buildSet { if (b2m) add(0); if (b70) add(1) }
    val near: List<Near> = remember(repo.version, repo.count, repo.at, center, radius, bands) {
        if (center == null) emptyList()
        else Relais.near(model.relais.all, center.first, center.second, radius, bands)
    }
    LaunchedEffect(near) { model.proposed.value = near.map { it.r } }
    val connected = ui.link == LinkState.Connected
    val list = ui.channels
    val existing = list.items.values
    val canWrite = connected && list.count >= 0
    val free = if (list.count >= 0) (list.max - 1 - list.count).coerceAtLeast(0) else 0
    val chosen = near.filter { it.r.id in picked && !known(it.r, existing) }
    val busy = progress != null

    Column(Modifier.fillMaxSize().padding(horizontal = 12.dp)) {
        Spacer(Modifier.height(8.dp))
        // la source de la liste
        Row(Modifier.horizontalScroll(rememberScrollState()), verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            Text("Source", color = RlDim, fontSize = 12.sp)
            fr.f4dvk.rd55sstv.relais.RelaisSource.entries.forEach { s ->
                FilterChip(selected = repo.source == s, enabled = !repo.downloading && !busy, colors = rlChips(),
                    onClick = { picked = emptySet(); scope.launch { model.relais.setSource(s) } },
                    label = { Text(s.label) })
            }
        }
        Text(repo.source.about, color = RlDim, fontSize = 12.sp)
        // la liste gardée par l'appli, et son téléchargement
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Text(when {
                repo.downloading -> "Téléchargement… %.1f Mo".format(repo.received / 1e6)
                repo.count == 0 -> "Aucune liste : téléchargez-la (" + when (repo.source) {
                    fr.f4dvk.rd55sstv.relais.RelaisSource.HEARHAM -> "10 Mo"
                    fr.f4dvk.rd55sstv.relais.RelaisSource.AVIATION -> "14 Mo"
                    else -> "2 Mo" } + ")."
                air -> "${repo.count} fréquences, liste du " +
                    SimpleDateFormat("dd/MM/yyyy", Locale.FRANCE).format(Date(repo.at))
                else -> "${repo.count} relais, liste du " +
                    SimpleDateFormat("dd/MM/yyyy", Locale.FRANCE).format(Date(repo.at))
            }, color = Color.White, fontSize = 13.sp, modifier = Modifier.weight(1f))
            Button(onClick = { scope.launch { model.relais.download() } }, enabled = !repo.downloading,
                colors = ButtonDefaults.buttonColors(containerColor = RlBlue)) {
                Text(if (repo.count == 0) "Télécharger" else "Mettre à jour")
            }
        }
        if (repo.error.isNotEmpty()) Text(repo.error, color = RlRed, fontSize = 12.sp)

        // le centre de la recherche
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Text(when {
                typed != null -> "Autour du locator ${grid.trim().uppercase()}"
                fix != null -> "Autour du téléphone (${Relais.locator(fix!!.lat, fix!!.lon)})"
                posOn -> "Position du téléphone en attente…"
                else -> "Pas de position : activez-la, ou donnez un locator."
            }, color = if (center != null) RlAmber else RlDim, fontSize = 13.sp, modifier = Modifier.weight(1f))
            if (!posOn) OutlinedButton(onClick = startPos) { Text("Ma position") }
            OutlinedTextField(value = grid, onValueChange = { v -> grid = v.filter { it.isLetterOrDigit() }.take(6).uppercase() },
                label = { Text("Locator") }, singleLine = true, isError = grid.isNotEmpty() && typed == null,
                modifier = Modifier.width(110.dp))
        }
        Row(Modifier.horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(6.dp),
            verticalAlignment = Alignment.CenterVertically) {
            listOf(10, 25, 50, 100, 200).forEach { km ->
                FilterChip(selected = radius == km, onClick = { radius = km }, colors = rlChips(),
                    label = { Text("$km km") })
            }
        }
        Row(Modifier.horizontalScroll(rememberScrollState()), horizontalArrangement = Arrangement.spacedBy(6.dp),
            verticalAlignment = Alignment.CenterVertically) {
            if (air) Text("118 à 137 MHz, AM. Les canaux créés sont en écoute seule.", color = RlDim, fontSize = 12.sp)
            else {
                FilterChip(selected = b2m, onClick = { b2m = !b2m }, colors = rlChips(), label = { Text("2 m") })
                FilterChip(selected = b70, onClick = { b70 = !b70 }, colors = rlChips(), label = { Text("70 cm") })
                Text("FM seulement : ce que le poste sait faire", color = RlDim, fontSize = 12.sp)
            }
        }

        // les relais trouvés
        Box(Modifier.weight(1f).fillMaxWidth()) {
            if (near.isEmpty()) {
                Text(when {
                    repo.count == 0 -> "Téléchargez la liste des relais."
                    center == null -> "Il manque le centre de la recherche."
                    air -> "Aucune fréquence aviation à moins de $radius km."
                    else -> "Aucun relais à moins de $radius km."
                }, color = RlDim, fontSize = 14.sp, textAlign = androidx.compose.ui.text.style.TextAlign.Center,
                    modifier = Modifier.align(Alignment.Center))
            } else LazyColumn(Modifier.fillMaxSize(), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                items(near, key = { it.r.id }) { n ->
                    val r = n.r
                    val c = chan(r)
                    val edited = edits.containsKey(r.id)
                    val known = known(r, existing)
                    val on = r.id in picked && !known
                    Row(Modifier.fillMaxWidth().clip(RoundedCornerShape(8.dp)).background(RlPanel)
                        .clickable(enabled = !busy) { editing = r }
                        .padding(end = 10.dp, top = 4.dp, bottom = 4.dp),
                        verticalAlignment = Alignment.CenterVertically) {
                        Checkbox(checked = on || known, enabled = !known && !busy, onCheckedChange = {
                            picked = if (r.id in picked) picked - r.id else picked + r.id
                        })
                        Column(Modifier.weight(1f)) {
                            Row(verticalAlignment = Alignment.CenterVertically) {
                                Text(c.name.ifEmpty { r.call }, color = Color.White, fontSize = 15.sp,
                                    fontWeight = FontWeight.Bold)
                                Spacer(Modifier.width(8.dp))
                                Text(r.mode, color = if (r.fm) RlGreen else RlAmber, fontSize = 12.sp)
                                if (edited) {
                                    Spacer(Modifier.width(8.dp))
                                    Text("corrigé", color = RlAmber, fontSize = 12.sp)
                                }
                                if (known) {
                                    Spacer(Modifier.width(8.dp))
                                    Text("déjà dans le poste", color = RlDim, fontSize = 12.sp)
                                }
                            }
                            Text(buildString {
                                append(if (c.am) (if (c.rxOnly) "AM, écoute seule" else "AM")
                                       else if (c.txHz == c.rxHz) "simplex"
                                       else "%+.1f MHz".format(Locale.US, (c.txHz - c.rxHz) / 1e6))
                                if (c.txTone >= 0)
                                    append("  CTCSS %.1f".format(Locale.US, MemChannel.CTCSS[c.txTone] / 10.0))
                                else if (!edited && r.toneDHz > 0)
                                    append("  CTCSS %.1f (hors table)".format(Locale.US, r.toneDHz / 10.0))
                            }, color = RlDim, fontSize = 12.sp, maxLines = 1)
                            Text(Relais.locator(r.lat, r.lon) + if (r.city.isNotEmpty()) "  ${r.city}" else "",
                                color = RlDim, fontSize = 12.sp, maxLines = 1)
                        }
                        Column(horizontalAlignment = Alignment.End) {
                            Text(rlMhz(c.rxHz), color = Color.White, fontSize = 15.sp,
                                fontFamily = FontFamily.Monospace)
                            Text("%.0f km %s".format(n.km, cardinal(n.azimuth)), color = RlAmber, fontSize = 12.sp)
                        }
                    }
                }
            }
        }

        editing?.let { r ->
            RelaisEditor(r, chan(r), edits.containsKey(r.id),
                onDismiss = { editing = null },
                onSave = { c ->
                    editing = null
                    // sans changement, rien n'est gardé : le relais suit toujours la liste
                    if (c.copy(pos = MemChannel.NEW) != chan(r).copy(pos = MemChannel.NEW))
                        model.relais.setEdit(r.id, c)
                    picked = picked + r.id
                },
                onReset = { editing = null; model.relais.setEdit(r.id, null) })
        }
        // création des canaux
        Row(Modifier.horizontalScroll(rememberScrollState()), verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            Text("Canaux non corrigés :", color = RlDim, fontSize = 12.sp)
            listOf("L", "M", "H").forEachIndexed { i, t ->
                FilterChip(selected = power == i, onClick = { power = i }, colors = rlChips(), label = { Text(t) })
            }
            FilterChip(selected = !wide, onClick = { wide = false }, colors = rlChips(), label = { Text("12.5K") })
            FilterChip(selected = wide, onClick = { wide = true }, colors = rlChips(), label = { Text("25K") })
        }
        val why = when {
            busy -> ""
            !connected -> "Connectez le poste pour créer les canaux."
            list.count < 0 -> if (list.loading) "Lecture des canaux du poste…"
                              else "Ce poste ne donne pas ses canaux par la liaison : son firmware est à mettre à jour."
            list.loading -> "Lecture des canaux du poste…"
            chosen.size > free -> "Il ne reste que $free place(s) dans le poste."
            else -> ""
        }
        if (why.isNotEmpty()) Text(why, color = RlDim, fontSize = 12.sp)
        if (result.isNotEmpty()) Text(result, color = RlAmber, fontSize = 12.sp)
        if (list.note.isNotEmpty()) Text(list.note, color = RlRed, fontSize = 12.sp)
        Row(Modifier.fillMaxWidth().padding(vertical = 6.dp), verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            // tout cocher (ceux de la liste affichée que le poste n'a pas déjà), ou tout décocher
            val pickable = near.filter { !known(it.r, existing) }.map { it.r.id }
            val allOn = pickable.isNotEmpty() && pickable.all { it in picked }
            OutlinedButton(enabled = !busy && (pickable.isNotEmpty() || picked.isNotEmpty()),
                onClick = { picked = if (allOn) emptySet() else pickable.toSet() }) {
                Text(if (allOn) "Aucun" else "Tout")
            }
            Button(modifier = Modifier.weight(1f),
                enabled = canWrite && !busy && !list.loading && chosen.isNotEmpty() && chosen.size <= free,
                colors = ButtonDefaults.buttonColors(containerColor = RlBlue),
                onClick = {
                    val todo = chosen.map { chan(it.r) }
                    result = ""
                    progress = 0 to todo.size
                    scope.launch {
                        val done = model.messages.saveChannels(todo) { n -> progress = n to todo.size }
                        progress = null
                        picked = emptySet()
                        result = if (done == todo.size) (if (done > 1) "$done canaux créés dans le poste."
                                                          else "1 canal créé dans le poste.")
                                 else "$done sur ${todo.size} canaux créés : le poste n'a pas confirmé la suite."
                    }
                }) {
                Text(progress?.let { (n, t) -> "Création… $n / $t" }
                    ?: if (chosen.isEmpty()) (if (air) "Cochez des fréquences" else "Cochez des relais") else if (chosen.size > 1) "Créer ${chosen.size} canaux" else "Créer 1 canal")
            }
        }
    }
}

/** Le canal d'un relais, à corriger avant de le créer (la liste a des erreurs). */
@Composable
private fun RelaisEditor(r: fr.f4dvk.rd55sstv.relais.Repeater, c: MemChannel, edited: Boolean,
                         onDismiss: () -> Unit, onSave: (MemChannel) -> Unit, onReset: () -> Unit) {
    ChannelEditor(c, onDismiss = onDismiss, onSave = onSave, onDelete = {},
        title = "Relais ${r.call}" + if (edited) " (corrigé)" else "", saveLabel = "Garder et cocher",
        onReset = if (edited) onReset else null)
}

/**
 * Onglet Position : la position lue par le téléphone, et son envoi au poste
 * connecté (pour la balise APRS des postes sans GPS).
 */
@Composable
fun PositionScreen(model: MainViewModel) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    val fix by PhonePosition.fix.collectAsStateWithLifecycle()
    val posOn by model.posRead.collectAsStateWithLifecycle()
    val send by model.posSend.collectAsStateWithLifecycle()
    val context = LocalContext.current
    val startPos = rememberPositionStarter(model)
    // l'âge affiché avance tout seul
    var now by remember { mutableStateOf(System.currentTimeMillis()) }
    LaunchedEffect(Unit) { while (true) { now = System.currentTimeMillis(); kotlinx.coroutines.delay(1_000) } }

    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.weight(1f)) {
                Text("Lire la position du téléphone", color = Color.White, fontSize = 16.sp)
                Text("GPS et réseau. Elle centre la recherche des relais.", color = RlDim, fontSize = 12.sp)
            }
            Switch(checked = posOn, onCheckedChange = { if (it) startPos() else model.setPosRead(false) })
        }
        if (posOn && PhonePosition.disabled(context))
            Text("La position est coupée dans les réglages du téléphone.", color = RlRed, fontSize = 13.sp)

        Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp)).background(RlPanel).padding(14.dp),
            verticalArrangement = Arrangement.spacedBy(4.dp)) {
            val f = fix
            if (f == null) Text(if (posOn) "En attente d'une position…" else "Lecture arrêtée.",
                color = RlDim, fontSize = 14.sp)
            else {
                Text("%.5f°  %.5f°".format(Locale.US, f.lat, f.lon), color = Color.White, fontSize = 20.sp,
                    fontFamily = FontFamily.Monospace)
                Text("Locator ${Relais.locator(f.lat, f.lon)}", color = RlAmber, fontSize = 15.sp)
                Text(buildString {
                    append(if (f.gps) "GPS" else "Réseau")
                    append(", précision ${f.accuracyM} m")
                    f.altM?.let { append(", altitude $it m") }
                }, color = RlDim, fontSize = 13.sp)
                Text(buildString {
                    f.speedKmh?.let { append("%.0f km/h".format(it)) }
                    f.course?.let { append("  route $it°") }
                    if (isNotEmpty()) append("  ·  ")
                    val age = ((now - f.at) / 1000).coerceAtLeast(0)
                    append(if (age < 90) "il y a $age s" else "il y a ${age / 60} min")
                }, color = RlDim, fontSize = 13.sp)
            }
        }

        Row(verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.weight(1f)) {
                Text("Donner la position au poste", color = Color.White, fontSize = 16.sp)
                Text("Pour les postes sans GPS (UV-5R Mini) : leur balise APRS part de là où est le téléphone. " +
                     "Envoyée à chaque changement et toutes les 30 s, liaison connectée.",
                    color = RlDim, fontSize = 12.sp)
            }
            Switch(checked = send, enabled = posOn, onCheckedChange = { model.setPosSend(it) })
        }
        if (send && posOn) {
            val connected = ui.link == LinkState.Connected
            val ack = ui.posAck
            Text(when {
                !connected -> "Liaison coupée : rien n'est envoyé."
                fix == null -> "Pas encore de position à envoyer."
                ack != 0L && now - ack < 90_000 -> "Le poste a pris la position (il y a ${((now - ack) / 1000).coerceAtLeast(0)} s)."
                else -> "Le poste n'a pas accusé réception : son firmware ne connaît peut-être pas encore cette fonction."
            }, color = if (connected && ack != 0L && now - ack < 90_000) RlGreen else RlAmber, fontSize = 13.sp)
        }
    }
}
