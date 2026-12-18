package fr.f4dvk.rd55sstv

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
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.FilterChip
import androidx.compose.material3.FilterChipDefaults
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import fr.f4dvk.rd55sstv.link.LinkState
import fr.f4dvk.rd55sstv.link.MemChannel
import kotlinx.coroutines.launch

private val ChPanel = Color(0xFF14233A)
private val ChBlue = Color(0xFF2F7BFF)
private val ChDim = Color(0xFF7F8FA6)
private val ChAmber = Color(0xFFFFB400)
private val ChGreen = Color(0xFF1F7A43)
private val ChRed = Color(0xFFFF6B5E)

private fun mhz(hz: Long): String {
    val s = "%d.%06d".format(hz / 1_000_000, hz % 1_000_000)
    return s.trimEnd('0').let { if (it.substringAfter('.').length < 3) it.padEnd(it.indexOf('.') + 4, '0') else it }
}
private fun tone(i: Int): String = if (i < 0) "aucun" else "%.1f".format(MemChannel.CTCSS[i] / 10.0)
private fun modeName(c: MemChannel): String =
    (if (c.am) "AM" else if (c.discri) "DISC" else "FM") + (if (c.wide) " 25K" else " 12.5K")

/**
 * Onglet Canaux : les canaux mémoire du poste, lus par la liaison. Un appui
 * sur un canal l'ouvre pour le modifier ou le supprimer ; « Ajouter » en crée
 * un à la fin de la liste. Le canal 200 est le canal APRS, toujours présent.
 */
@Composable
fun ChannelsScreen(model: MainViewModel) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    val scope = rememberCoroutineScope()
    val connected = ui.link == LinkState.Connected
    val list = ui.channels
    var edit by remember { mutableStateOf<MemChannel?>(null) }

    // le relais derrière chaque canal, quand la liste des relais le connaît : son locator
    val rel by model.relais.ui.collectAsStateWithLifecycle()
    val fix by PhonePosition.fix.collectAsStateWithLifecycle()
    LaunchedEffect(Unit) { model.relais.load() }
    val grids = remember(list.items, rel.version, fix?.let { (it.lat * 10).toInt() to (it.lon * 10).toInt() }) {
        list.items.mapNotNull { (pos, c) ->
            val R = fr.f4dvk.rd55sstv.relais.Relais
            // le locator gardé par le poste d'abord ; sinon celui du relais retrouvé dans la liste
            if (c.hasPlace) pos to R.locator(c.lat!!, c.lon!!)
            else R.match(c, model.relais.all, fix?.lat, fix?.lon)?.let { pos to R.locator(it.lat, it.lon) + " ?" }
        }.toMap()
    }

    // première ouverture, ou reconnexion : lire la liste
    LaunchedEffect(connected) { if (connected && list.count < 0) model.messages.refreshChannels() }

    Column(Modifier.fillMaxSize().padding(horizontal = 12.dp)) {
        Spacer(Modifier.height(8.dp))
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            Text(when {
                !connected -> "Liaison coupée"
                list.count < 0 -> if (list.loading) "Lecture…" else "Canaux non lus"
                else -> "${list.count} canal(aux) sur ${list.max - 1}" + if (list.loading) "  · lecture…" else ""
            }, color = Color.White, fontSize = 14.sp, modifier = Modifier.weight(1f))
            OutlinedButton(onClick = { model.messages.refreshChannels() }, enabled = connected) { Text("Actualiser") }
            Button(onClick = { edit = MemChannel(rxHz = ui.status.freqHz.takeIf { it > 0 } ?: 145_500_000,
                                                 txHz = ui.status.freqHz.takeIf { it > 0 } ?: 145_500_000) },
                enabled = connected && list.count in 0 until (list.max - 1),
                colors = ButtonDefaults.buttonColors(containerColor = ChBlue)) { Text("Ajouter") }
        }
        if (list.note.isNotEmpty()) Text(list.note, color = ChRed, fontSize = 12.sp)
        if (connected && list.count < 0 && !list.loading)
            Text("Ce poste ne répond pas à la demande de liste : son firmware ne gère pas encore les canaux par la liaison.",
                color = ChDim, fontSize = 12.sp)
        Spacer(Modifier.height(6.dp))
        val rows = list.items.values.sortedBy { it.pos }
        if (rows.isEmpty()) {
            Box(Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
                Text(if (connected) (if (list.loading) "Lecture des canaux…" else "Aucun canal.")
                     else "Connectez la liaison (bouton en haut).", color = ChDim, fontSize = 14.sp)
            }
        } else LazyColumn(Modifier.fillMaxSize(), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            items(rows, key = { it.pos }) { c ->
                Row(Modifier.fillMaxWidth().clip(RoundedCornerShape(8.dp)).background(ChPanel)
                    .clickable(enabled = connected) { edit = c }.padding(10.dp),
                    verticalAlignment = Alignment.CenterVertically) {
                    Text("%d".format(c.pos + 1), color = if (c.isAprs) ChAmber else ChDim, fontSize = 15.sp,
                        fontFamily = FontFamily.Monospace, modifier = Modifier.width(40.dp))
                    Column(Modifier.weight(1f)) {
                        Text(c.name.ifEmpty { "(sans nom)" }, color = Color.White, fontSize = 15.sp,
                            fontWeight = FontWeight.Bold, maxLines = 1)
                        val off = c.txHz - c.rxHz
                        Text(buildString {
                            append(modeName(c))
                            if (off != 0L) append("  %+.3f".format(off / 1_000_000.0))
                            if (c.rxTone >= 0 || c.txTone >= 0) append("  CTCSS ${tone(c.txTone)}/${tone(c.rxTone)}")
                            if (c.rxDcs != 0 || c.txDcs != 0) append("  DCS")
                            append("  ${when { c.powerMw >= 4000 -> "H"; c.powerMw >= 2000 -> "M"; else -> "L" }}")
                            if (c.rxOnly) append("  RX seul")
                            grids[c.pos]?.let { append("  $it") }
                        }, color = ChDim, fontSize = 12.sp, maxLines = 1)
                    }
                    Text(mhz(c.rxHz), color = Color.White, fontSize = 16.sp, fontFamily = FontFamily.Monospace)
                }
            }
        }
    }

    edit?.let { c0 ->
        ChannelEditor(c0,
            onDismiss = { edit = null },
            onSave = { c -> edit = null; scope.launch { model.messages.saveChannel(c) } },
            onDelete = { edit = null; scope.launch { model.messages.deleteChannel(c0.pos) } })
    }
}

@Composable
private fun chips() = FilterChipDefaults.filterChipColors(
    selectedContainerColor = ChGreen, selectedLabelColor = Color.White)

private val ChCard = Color(0xFF1B2E4B)
private val ChBack = Color(0xFF0B1626)

/** Un bloc de l'éditeur : un titre discret au-dessus d'un panneau arrondi. */
@Composable
private fun Section(title: String, content: @Composable () -> Unit) {
    Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
        Text(title.uppercase(), color = ChDim, fontSize = 11.sp, fontWeight = FontWeight.Bold,
            letterSpacing = 1.sp)
        Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(12.dp)).background(ChCard).padding(12.dp),
            verticalArrangement = Arrangement.spacedBy(10.dp)) { content() }
    }
}

/** Un choix parmi quelques-uns, en bandeau de boutons égaux sur toute la largeur. */
@Composable
private fun Choice(options: List<String>, selected: Int, onPick: (Int) -> Unit) {
    Row(Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp)).background(ChBack).padding(3.dp),
        horizontalArrangement = Arrangement.spacedBy(3.dp)) {
        options.forEachIndexed { i, t ->
            Box(Modifier.weight(1f).clip(RoundedCornerShape(8.dp))
                    .background(if (i == selected) ChBlue else Color.Transparent)
                    .clickable { onPick(i) }.padding(vertical = 10.dp),
                contentAlignment = Alignment.Center) {
                Text(t, color = if (i == selected) Color.White else ChDim, fontSize = 14.sp,
                    fontWeight = if (i == selected) FontWeight.Bold else FontWeight.Normal, maxLines = 1)
            }
        }
    }
}

/** Le choix d'une tonalité : une ligne « titre … valeur » qui déroule la table. */
@Composable
private fun TonePicker(label: String, value: Int, onPick: (Int) -> Unit) {
    var open by remember { mutableStateOf(false) }
    Box {
        Row(Modifier.fillMaxWidth().clip(RoundedCornerShape(8.dp)).clickable { open = true }
                .padding(vertical = 8.dp), verticalAlignment = Alignment.CenterVertically) {
            Text(label, color = Color.White, fontSize = 14.sp, modifier = Modifier.weight(1f))
            Text(if (value < 0) "aucune" else "${tone(value)} Hz",
                color = if (value < 0) ChDim else ChAmber, fontSize = 15.sp, fontFamily = FontFamily.Monospace)
            Text("  ▾", color = ChDim, fontSize = 14.sp)
        }
        DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
            DropdownMenuItem(text = { Text("aucune") }, onClick = { open = false; onPick(-1) })
            MemChannel.CTCSS.indices.forEach { i ->
                DropdownMenuItem(text = { Text("${tone(i)} Hz") }, onClick = { open = false; onPick(i) })
            }
        }
    }
}

/**
 * L'éditeur d'un canal, en feuille sur presque tout l'écran : en-tête (nom,
 * fréquence, décalage), puis un bloc par sujet. Sert aux canaux du poste et
 * aux relais à corriger avant de les créer.
 */
@Composable
internal fun ChannelEditor(c0: MemChannel, onDismiss: () -> Unit, onSave: (MemChannel) -> Unit,
                           onDelete: () -> Unit, title: String? = null, saveLabel: String = "Enregistrer",
                           onReset: (() -> Unit)? = null) {
    val isNew = c0.pos == MemChannel.NEW
    var name by remember { mutableStateOf(c0.name) }
    var rx by remember { mutableStateOf(mhz(c0.rxHz)) }
    var tx by remember { mutableStateOf(mhz(c0.txHz)) }
    var mod by remember { mutableStateOf(if (c0.am) 2 else if (c0.discri) 1 else 0) }
    var wide by remember { mutableStateOf(c0.wide) }
    var pwr by remember { mutableStateOf(when { c0.powerMw >= 4000 -> 2; c0.powerMw >= 2000 -> 1; else -> 0 }) }
    var rxOnly by remember { mutableStateOf(c0.rxOnly) }
    var rxTone by remember { mutableStateOf(c0.rxTone) }
    var txTone by remember { mutableStateOf(c0.txTone) }
    var sure by remember { mutableStateOf(false) }
    // le locator de la station : celui de la position gardée, modifiable à la main
    val grid0 = if (c0.hasPlace) fr.f4dvk.rd55sstv.relais.Relais.locator(c0.lat!!, c0.lon!!) else ""
    var grid by remember { mutableStateOf(grid0) }
    val gridPos = fr.f4dvk.rd55sstv.relais.Relais.fromLocator(grid)
    val gridOk = grid.isBlank() || gridPos != null

    fun hz(s: String): Long? = s.trim().replace(',', '.').toDoubleOrNull()
        ?.takeIf { it in 18.0..1300.0 }?.let { Math.round(it * 1_000_000) }
    val rxHz = hz(rx); val txHz = hz(tx)
    val ok = rxHz != null && txHz != null && gridOk
    val shift = if (ok) txHz!! - rxHz!! else 0L

    androidx.compose.ui.window.Dialog(onDismissRequest = onDismiss,
        properties = androidx.compose.ui.window.DialogProperties(usePlatformDefaultWidth = false)) {
        Column(Modifier.fillMaxWidth(0.94f).clip(RoundedCornerShape(18.dp)).background(ChPanel)) {
            // en-tête : ce que sera le canal, d'un coup d'œil
            Column(Modifier.fillMaxWidth().background(ChCard).padding(horizontal = 18.dp, vertical = 14.dp)) {
                Text(title ?: when { isNew -> "Nouveau canal"; c0.isAprs -> "Canal APRS (200)"
                                     else -> "Canal ${c0.pos + 1}" }, color = ChDim, fontSize = 13.sp)
                Row(verticalAlignment = Alignment.Bottom) {
                    Text(if (rxHz != null) mhz(rxHz) else "—", color = Color.White, fontSize = 30.sp,
                        fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
                    Text(" MHz", color = ChDim, fontSize = 14.sp, modifier = Modifier.padding(bottom = 5.dp))
                    Spacer(Modifier.weight(1f))
                    Text(when {
                        rxOnly -> "RX seul"
                        !ok -> ""
                        shift == 0L -> "simplex"
                        else -> "%+.3f".format(java.util.Locale.US, shift / 1e6)
                    }, color = ChAmber, fontSize = 16.sp, fontFamily = FontFamily.Monospace,
                        modifier = Modifier.padding(bottom = 4.dp))
                }
            }
            Column(Modifier.weight(1f, fill = false).verticalScroll(rememberScrollState())
                    .padding(horizontal = 16.dp, vertical = 14.dp),
                verticalArrangement = Arrangement.spacedBy(14.dp)) {
                if (!c0.isAprs) OutlinedTextField(value = name,
                    onValueChange = { v -> name = v.filter { it.code in 32..126 }.take(16) },
                    label = { Text("Nom (16 caractères)") }, singleLine = true, modifier = Modifier.fillMaxWidth())

                Section("Fréquences") {
                    Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                        OutlinedTextField(value = rx, onValueChange = { v ->
                                // l'émission suit la réception : le décalage est gardé
                                val old = hz(rx); val t = hz(tx); val new = hz(v)
                                if (old != null && t != null && new != null) tx = mhz(new + (t - old))
                                else if (tx == rx) tx = v
                                rx = v
                            },
                            label = { Text("Réception") }, singleLine = true, isError = rxHz == null,
                            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                            modifier = Modifier.weight(1f))
                        OutlinedTextField(value = tx, onValueChange = { tx = it },
                            label = { Text("Émission") }, singleLine = true, isError = txHz == null,
                            keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
                            modifier = Modifier.weight(1f))
                    }
                    // les décalages usuels, d'un appui : tous visibles, sur deux rangées
                    listOf(
                        listOf(0L to "simplex", -600_000L to "−0,6", 600_000L to "+0,6", -7_600_000L to "−7,6"),
                        listOf(-1_600_000L to "−1,6", 1_600_000L to "+1,6", 9_400_000L to "+9,4",
                               -9_400_000L to "−9,4")).forEach { line ->
                        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                            line.forEach { (d, t) ->
                                val on = ok && shift == d
                                Box(Modifier.weight(1f).clip(RoundedCornerShape(8.dp))
                                        .background(if (on) ChGreen else ChBack)
                                        .clickable(enabled = rxHz != null) { rxHz?.let { tx = mhz(it + d) } }
                                        .padding(vertical = 9.dp), contentAlignment = Alignment.Center) {
                                    Text(t, color = if (on) Color.White else ChDim, fontSize = 14.sp, maxLines = 1,
                                        fontWeight = if (on) FontWeight.Bold else FontWeight.Normal)
                                }
                            }
                        }
                    }
                }

                Section("Modulation") {
                    Choice(listOf("FM", "DISC", "AM"), mod) { mod = it }
                    Choice(listOf("Étroit 12,5 kHz", "Large 25 kHz"), if (wide) 1 else 0) { wide = it == 1 }
                }

                Section("Émission") {
                    Choice(listOf("Basse", "Moyenne", "Haute"), pwr) { pwr = it }
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        Text("Réception seule", color = Color.White, fontSize = 14.sp, modifier = Modifier.weight(1f))
                        androidx.compose.material3.Switch(checked = rxOnly, onCheckedChange = { rxOnly = it })
                    }
                }

                Section("Tonalités CTCSS") {
                    TonePicker("À l'émission (ouvre le relais)", txTone) { txTone = it }
                    TonePicker("À la réception (silencieux)", rxTone) { rxTone = it }
                    if (c0.rxDcs != 0 || c0.txDcs != 0)
                        Text("Ce canal a un code DCS : il est conservé tel quel.", color = ChDim, fontSize = 12.sp)
                }

                if (!c0.isAprs) Section("Position de la station") {
                    OutlinedTextField(value = grid,
                        onValueChange = { v -> grid = v.filter { it.isLetterOrDigit() }.take(6).uppercase() },
                        label = { Text("Locator (JN18EU), vide = aucun") }, singleLine = true, isError = !gridOk,
                        modifier = Modifier.fillMaxWidth())
                    Text("Gardé dans le poste avec le canal : il place le relais sur la carte.",
                        color = ChDim, fontSize = 12.sp)
                }

                if (onReset != null)
                    OutlinedButton(onClick = onReset, modifier = Modifier.fillMaxWidth()) {
                        Text("Revenir aux données de la liste")
                    }
                if (!isNew && !c0.isAprs)
                    OutlinedButton(onClick = { if (sure) onDelete() else sure = true },
                        modifier = Modifier.fillMaxWidth()) {
                        Text(if (sure) "Confirmer la suppression" else "Supprimer ce canal", color = ChRed)
                    }
            }
            // pied : toujours visible, hors du défilement
            Row(Modifier.fillMaxWidth().background(ChCard).padding(horizontal = 16.dp, vertical = 10.dp),
                horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                OutlinedButton(onClick = onDismiss, modifier = Modifier.weight(1f)) { Text("Annuler") }
                Button(enabled = ok, modifier = Modifier.weight(1.4f),
                    colors = ButtonDefaults.buttonColors(containerColor = ChBlue), onClick = {
                        onSave(c0.copy(name = if (c0.isAprs) c0.name else name.trim(), rxHz = rxHz!!, txHz = txHz!!,
                            am = mod == 2, discri = mod == 1, wide = wide,
                            powerMw = intArrayOf(1000, 2500, 5000)[pwr], rxOnly = rxOnly,
                            rxTone = rxTone, txTone = txTone, mode = 1,
                            // locator inchangé : la position exacte est gardée ; changé : son centre
                            lat = if (grid.equals(grid0, true)) c0.lat else gridPos?.first,
                            lon = if (grid.equals(grid0, true)) c0.lon else gridPos?.second))
                    }) { Text(saveLabel, maxLines = 1) }
            }
        }
    }
}
