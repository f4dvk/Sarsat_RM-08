package fr.f4dvk.rd55sstv

import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.aspectRatio
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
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
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import fr.f4dvk.rd55sstv.link.LinkState
import fr.f4dvk.rd55sstv.link.PanelVfo
import fr.f4dvk.rd55sstv.link.RadioPanel
import fr.f4dvk.rd55sstv.link.RadioStatus
import kotlinx.coroutines.delay
import kotlinx.coroutines.launch
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.foundation.gestures.detectTapGestures
import fr.f4dvk.rd55sstv.link.AudioBridge

// les couleurs de l'écran du poste
private val ScrBg = Color(0xFF000000)
private val ScrRow = Color(0xFF081428)
private val ScrCyan = Color(0xFF00E5FF)
private val ScrAmber = Color(0xFFFFB400)
private val ScrGreen = Color(0xFF2EFF32)
private val ScrMagenta = Color(0xFFFF2BD6)
private val ScrViolet = Color(0xFFC08CFF)
private val ScrLabel = Color(0xFF94969C)
private val ScrDim = Color(0xFF5A6068)
private val ScrLine = Color(0xFF283040)
private val ScrRed = Color(0xFFFF3020)

/**
 * RM-08 : le patch SSB du SI4732 (USB / LSB du récepteur HF). Il appartient
 * à Silicon Labs : l'appli le prend dans le firmware Radtel d'origine que
 * l'utilisateur choisit, et l'envoie au poste, qui le garde en mémoire.
 */
@Composable
private fun SsbCard(model: MainViewModel, connected: Boolean, ssb: Int) {
    val step by model.ssbStep.collectAsStateWithLifecycle()
    val pick = rememberLauncherForActivityResult(ActivityResultContracts.OpenDocument()) { uri ->
        if (uri != null) model.installSsb(uri)
    }
    Column(Modifier.widthIn(max = 380.dp).fillMaxWidth().clip(RoundedCornerShape(10.dp))
        .background(Color(0xFF14233A)).padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Text("Récepteur HF : patch SSB", color = Color.White, fontSize = 15.sp, fontWeight = FontWeight.Bold)
        val (txt, col) = when (ssb) {
            1 -> "Installé dans le poste : l'USB et la LSB marchent, les mises à jour du firmware le gardent." to ScrGreen
            2 -> "Dans le firmware seulement : sa copie dans la mémoire du poste a échoué." to ScrAmber
            0 -> "Absent : pas d'USB ni de LSB (l'AM et la FM marchent sans lui)." to ScrAmber
            else -> "Le firmware du poste est trop ancien pour l'installer par Bluetooth." to ScrLabel
        }
        Text(txt, color = col, fontSize = 13.sp)
        when (val s = step) {
            is Step.Sending -> {
                LinearProgressIndicator(progress = { s.done.toFloat() / s.total.coerceAtLeast(1) },
                    modifier = Modifier.fillMaxWidth().height(6.dp))
                Text("Envoi : %d %%".format(s.done * 100L / s.total.coerceAtLeast(1)),
                    color = Color.White, fontSize = 13.sp)
            }
            Step.Searching, Step.Connecting -> LinearProgressIndicator(Modifier.fillMaxWidth().height(6.dp))
            is Step.Done -> Text(s.message, color = ScrGreen, fontSize = 13.sp, fontWeight = FontWeight.SemiBold)
            is Step.Failed -> Text(s.message, color = Color(0xFFFF6B5E), fontSize = 13.sp, fontWeight = FontWeight.SemiBold)
            Step.Idle -> {}
        }
        if (step.busy) {
            OutlinedButton(onClick = model::cancelSsb, modifier = Modifier.fillMaxWidth()) { Text("Annuler") }
        } else {
            Button(onClick = { model.dismissSsb(); pick.launch(arrayOf("*/*")) },
                enabled = connected && ssb in 0..2, modifier = Modifier.fillMaxWidth()) {
                Text(if (ssb == 1) "Réinstaller depuis le firmware d'origine…" else "Installer depuis le firmware d'origine…")
            }
        }
        Text("Choisissez le fichier .binX du firmware Radtel d'origine du RM-08 (V0.15). " +
            "Le patch appartient à Silicon Labs : l'appli ne le fournit pas, elle le prend dans votre fichier.",
            color = ScrLabel, fontSize = 12.sp)
    }
}

private fun step(hz: Long): String = when {
    hz <= 0L -> "-"
    hz % 1000L == 0L -> "${hz / 1000}K"
    else -> "%.2fK".format(hz / 1000.0).replace(".50K", ".5K")
}

/**
 * Onglet Écran : la copie de l'écran principal du poste. Sur le RM-08, ses
 * trois VFO (trame PANEL) ; sur le RD-55, le VFO en service (état du POLL).
 * Un appui sur un autre VFO le met en service, sur la fréquence du VFO en
 * service ouvre le pavé numérique, sur son mode la liste des modes.
 */
/**
 * RM-08 : alternat et son par le téléphone. « Son » fait jouer au téléphone
 * ce que le poste reçoit, envoyé sur la liaison de données ; un appui sur la
 * tuile passe le poste en émission avec le micro du téléphone, le suivant
 * revient en réception (coupure d'office après 6 minutes).
 */
/** Durée la plus longue d'une émission lancée par la tuile. */
private const val PTT_MAX_MS = 6 * 60_000L

@Composable
private fun PttTile(model: MainViewModel, enabled: Boolean) {
    val ctx = LocalContext.current
    val scope = rememberCoroutineScope()
    var audio by remember { mutableStateOf(false) }
    var down by remember { mutableStateOf(false) }
    var note by remember { mutableStateOf("") }
    val bridge = remember { AudioBridge() }
    // la voix du micro : une file courte, vidée dans l'ordre vers le poste
    val voice = remember { kotlinx.coroutines.channels.Channel<ByteArray>(6) }
    var sent by remember { mutableStateOf(0) }
    var lost by remember { mutableStateOf(0) }
    var keyed by remember { mutableStateOf(false) }
    LaunchedEffect(Unit) { for (b in voice) { if (model.messages.voice(b)) sent++ else lost++ } }
    val ask = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { ok ->
        if (!ok) note = "Micro du téléphone refusé : l'émission garde le micro du poste."
    }
    DisposableEffect(Unit) {
        bridge.onVoice = { if (voice.trySend(it).isFailure) lost++ }
        model.messages.onAudio = { bridge.feed(it) }
        onDispose { model.messages.onAudio = null; bridge.transmit(false); bridge.stop(); scope.launch { model.messages.ptt(false, false) } }
    }
    // alternat tenu : une trame toutes les 400 ms, relâché : une trame d'arrêt
    // la même trame demande au poste le son reçu : répétée tant qu'il est écouté
    // garde-fou : pas d'émission oubliée, ni tenue une fois la liaison perdue
    var cut by remember { mutableStateOf(false) }
    LaunchedEffect(down) { if (down) { cut = false; delay(PTT_MAX_MS); cut = true; down = false } }
    LaunchedEffect(enabled) { if (!enabled) down = false }
    LaunchedEffect(Unit) {
        if (ctx.checkSelfPermission(android.Manifest.permission.RECORD_AUDIO) !=
            android.content.pm.PackageManager.PERMISSION_GRANTED) ask.launch(android.Manifest.permission.RECORD_AUDIO)
    }
    LaunchedEffect(down, audio) {
        // le micro du téléphone dès qu'il est permis, que l'écoute soit ouverte ou non
        val mic = ctx.checkSelfPermission(android.Manifest.permission.RECORD_AUDIO) ==
            android.content.pm.PackageManager.PERMISSION_GRANTED
        // bilan de l'émission précédente : blocs de voix (40 ms) partis et perdus
        if (down) { sent = 0; lost = 0; keyed = true }
        else if (keyed) {
            keyed = false
            note = if (cut) "Émission coupée d'office après 6 minutes."
                   else if (!mic) "Micro du téléphone refusé : émission par le micro du poste."
                   else if (sent + lost > 0) "Voix : $sent blocs envoyés, $lost perdus"
                   else "Voix : aucun bloc (micro du téléphone muet)"
        }
        bridge.transmit(down && mic)
        model.messages.ptt(down, audio, mic)
        while (down || audio) { delay(if (down) 400 else 1500); model.messages.ptt(down, audio, mic) }
    }
    Row(Modifier.widthIn(max = 380.dp).fillMaxWidth(), verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        OutlinedButton(onClick = {
            if (audio) { bridge.stop(); audio = false; note = "" }
            else {
                note = bridge.start() ?: ""; audio = bridge.running
            }
        }) { Text(if (audio) "Son : oui" else "Son : non", fontSize = 13.sp) }
        Box(Modifier.weight(1f).height(64.dp).clip(RoundedCornerShape(10.dp))
            .background(if (!enabled) ScrLine else if (down) ScrRed else Color(0xFF7A1F1F))
            .pointerInput(enabled) {
                // un appui passe en émission, le suivant revient en réception
                if (enabled) detectTapGestures(onTap = { down = !down })
            }, contentAlignment = Alignment.Center) {
            Text(if (down) "ÉMISSION — appui : fin" else "PTT", color = Color.White, fontSize = 20.sp, fontWeight = FontWeight.Bold)
        }
    }
    if (note.isNotEmpty()) Text(note, color = ScrAmber, fontSize = 12.sp)
}

@Composable
fun RadioScreen(model: MainViewModel) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    val scope = rememberCoroutineScope()
    val connected = ui.link == LinkState.Connected
    val now = System.currentTimeMillis()
    val st = ui.status
    val fresh = connected && st.at != 0L && now - st.at < 4_000

    DisposableEffect(Unit) {
        model.messages.watchPanel(true)
        onDispose { model.messages.watchPanel(false) }
    }

    // le RM-08 décrit son écran ; sinon un seul VFO, tiré de l'état du poste
    val hasPanel = connected && ui.panel.vfo.size == 3 && now - ui.panel.at < 4_000
    // le RM-08 n'a que deux VFO : le troisième emplacement de la trame reste vide
    val panel: RadioPanel = if (hasPanel) ui.panel.copy(vfo = ui.panel.vfo.take(st.vfoCount)) else RadioPanel(
        active = 0, status = 1, rssi = st.rssi,
        vfo = listOf(PanelVfo(rxHz = st.freqHz,
            mode = when { st.rxMode == 0xFF -> 3; st.modulation == 2 -> 1; st.modulation == 1 -> 2; else -> 0 },
            wide = !st.narrow)))
    val inDecoder = fresh && st.rxMode == 0xFF && st.kind != 0xFF

    var pad by remember { mutableStateOf(false) }
    var modes by remember { mutableStateOf(false) }

    Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(12.dp),
        horizontalAlignment = Alignment.CenterHorizontally) {
        Column(Modifier.widthIn(max = 380.dp).fillMaxWidth().aspectRatio(0.75f)
            .clip(RoundedCornerShape(10.dp)).background(ScrBg)
            .border(1.dp, ScrLine, RoundedCornerShape(10.dp)).padding(6.dp)) {
            // barre d'état : VFO en service, réception / émission, batterie
            Row(Modifier.fillMaxWidth().height(26.dp), verticalAlignment = Alignment.CenterVertically) {
                Box(Modifier.background(ScrCyan, RoundedCornerShape(3.dp)).padding(horizontal = 8.dp, vertical = 2.dp)) {
                    Text(if (hasPanel) "VFO ${"ABC"[panel.active]}" else st.modelName,
                        color = Color.Black, fontSize = 14.sp, fontWeight = FontWeight.Bold)
                }
                Spacer(Modifier.width(10.dp))
                val (txt, col) = when {
                    !fresh -> "---" to ScrDim
                    st.sstvTx || panel.status == 2 -> "TX" to ScrRed
                    inDecoder -> RadioStatus.kindName(st.kind) to ScrMagenta
                    hasPanel && panel.status == 0 -> "STBY" to ScrLabel
                    else -> "RX" to ScrGreen
                }
                Text(txt, color = col, fontSize = 14.sp, fontWeight = FontWeight.Bold)
                Spacer(Modifier.weight(1f))
                if (hasPanel && st.hasVbat) Text("%.1fV  %d%%".format(panel.vbat / 1000.0, panel.charge),
                    color = Color.White, fontSize = 13.sp, fontFamily = FontFamily.Monospace)
            }
            Spacer(Modifier.height(4.dp))
            panel.vfo.forEachIndexed { i, v ->
                val act = i == panel.active
                Column(Modifier.fillMaxWidth().weight(1f).padding(vertical = 2.dp)
                    .clip(RoundedCornerShape(6.dp))
                    .background(if (act) ScrRow else ScrBg)
                    .border(1.dp, if (act) ScrCyan else ScrLine, RoundedCornerShape(6.dp))
                    .clickable(enabled = connected && hasPanel && !act) {
                        scope.launch { model.messages.vfoSel(i) }
                    }
                    .padding(horizontal = 8.dp, vertical = 4.dp),
                    verticalArrangement = Arrangement.Center) {
                    Row(verticalAlignment = Alignment.CenterVertically) {
                        if (hasPanel) {
                            Box(Modifier.background(if (act) ScrCyan else ScrBg, RoundedCornerShape(3.dp))
                                .border(1.dp, if (act) ScrCyan else ScrDim, RoundedCornerShape(3.dp))
                                .padding(horizontal = 6.dp, vertical = 2.dp)) {
                                Text("${"ABC"[i]}", color = if (act) Color.Black else ScrDim,
                                    fontSize = 18.sp, fontWeight = FontWeight.Bold)
                            }
                            Spacer(Modifier.width(8.dp))
                        }
                        // la fréquence : un appui (VFO en service) ouvre le pavé
                        val f = v.rxHz
                        Row(Modifier.clickable(enabled = connected && act) { pad = true },
                            verticalAlignment = Alignment.Bottom) {
                            Text(if (f == 0L) "---.---" else "%d.%03d".format(f / 1_000_000, (f % 1_000_000) / 1_000),
                                color = if (act) Color.White else ScrLabel,
                                fontSize = if (act) 36.sp else 30.sp, fontWeight = FontWeight.Bold,
                                fontFamily = FontFamily.Monospace)
                            Text("%02d".format((f % 1_000) / 10), color = if (act) ScrViolet else ScrDim,
                                fontSize = 18.sp, fontFamily = FontFamily.Monospace,
                                modifier = Modifier.padding(start = 2.dp, bottom = 5.dp))
                        }
                        Spacer(Modifier.weight(1f))
                        if (v.aprs) Box(Modifier.background(ScrMagenta, RoundedCornerShape(3.dp))
                            .padding(horizontal = 5.dp, vertical = 1.dp)) {
                            Text("APRS", color = Color.Black, fontSize = 11.sp, fontWeight = FontWeight.Bold)
                        }
                    }
                    // mode et largeur (un appui ouvre la liste), décalage, canal
                    Row(verticalAlignment = Alignment.CenterVertically,
                        horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                        val mode = when (v.mode) { 1 -> "AM"; 2 -> "DISC"; 3 -> "DEC"; else -> "FM" }
                        Text("$mode ${if (v.wide) "25K" else "12.5K"}",
                            color = if (act) ScrAmber else ScrLabel, fontSize = 14.sp, fontWeight = FontWeight.Bold,
                            modifier = Modifier.clickable(enabled = connected && act) { modes = true })
                        if (v.txOffHz != 0) Text("%+.3f".format(v.txOffHz / 1_000_000.0),
                            color = ScrLabel, fontSize = 13.sp, fontFamily = FontFamily.Monospace)
                        if (hasPanel) Text(if (v.memory) "M${v.chan} ${v.name}" else "VFO",
                            color = if (act) ScrCyan else ScrLabel, fontSize = 13.sp, maxLines = 1)
                    }
                    if (act) {
                        if (hasPanel) Row(horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                            Text("STEP ${step(panel.stepHz)}", color = ScrLabel, fontSize = 12.sp)
                            Text("SQL ${panel.sql}", color = ScrLabel, fontSize = 12.sp)
                            Text("PWR ${v.power}", color = ScrLabel, fontSize = 12.sp)
                            if (panel.dual) Text("2 RX", color = ScrMagenta, fontSize = 12.sp)
                        }
                        // S-mètre : rien squelch fermé, comme sur le poste
                        val open = fresh && (!hasPanel || panel.status != 0)
                        val rssi = if (hasPanel) panel.rssi else st.rssi
                        Row(verticalAlignment = Alignment.CenterVertically) {
                            var lit = 0
                            if (open) for (k in 0 until 22) {
                                val thr = if (k < 18) -141 + 3 * k else -83 + 10 * (k - 18)
                                if (rssi >= thr) lit = k + 1
                            }
                            Row(Modifier.weight(1f), horizontalArrangement = Arrangement.spacedBy(2.dp)) {
                                for (k in 0 until 22) Box(Modifier.weight(1f).height(8.dp).background(
                                    if (k < lit) (if (k < 12) ScrGreen else if (k < 18) ScrAmber else ScrRed) else ScrLine))
                            }
                            Text(if (open) "  $rssi dBm" else "", color = ScrGreen, fontSize = 13.sp,
                                fontFamily = FontFamily.Monospace, modifier = Modifier.width(84.dp))
                        }
                    }
                }
            }
        }
        Spacer(Modifier.height(10.dp))
        if (inDecoder) {
            Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                Text("Le poste est en mode ${RadioStatus.kindName(st.kind)}.", color = Color.White, fontSize = 13.sp)
                OutlinedButton(onClick = { scope.launch { model.messages.setMode(0xFF) } }) { Text("Retour FM") }
            }
            Spacer(Modifier.height(6.dp))
        }
        if (st.model == 4) {
            PttTile(model, connected && fresh && !inDecoder)
            Spacer(Modifier.height(8.dp))
        }
        Text(when {
            !connected -> "Connectez la liaison (bouton en haut)."
            hasPanel -> "Appui sur un VFO : le mettre en service. Sur sa fréquence : la changer. Sur son mode : le choisir."
            else -> "Appui sur la fréquence : la changer. Sur le mode : le choisir."
        }, color = ScrLabel, fontSize = 12.sp)
        // RM-08 : le patch SSB du récepteur HF
        if (st.isRm08) {
            Spacer(Modifier.height(14.dp))
            SsbCard(model, connected, st.ssb)
        }
    }

    if (pad) FreqPad(onDismiss = { pad = false }, onApply = { hz ->
        pad = false
        scope.launch { model.messages.setMode(st.kind, hz) }
    })
    if (modes) AlertDialog(
        onDismissRequest = { modes = false },
        containerColor = Color(0xFF14233A),
        title = { Text("Mode du poste", color = Color.White, fontSize = 17.sp) },
        text = {
            Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                listOf("FM large (25 kHz)" to 0x00, "FM étroite (12,5 kHz)" to 0x10,
                       "DISC large" to 0x01, "DISC étroit" to 0x11, "AM" to 0x02).forEach { (name, rx) ->
                    val cur = !inDecoder && st.rxMode != 0xFF && st.rxMode == rx
                    Button(onClick = { modes = false; scope.launch { model.messages.setMode(0xFF, 0, rx) } },
                        modifier = Modifier.fillMaxWidth(),
                        colors = ButtonDefaults.buttonColors(
                            containerColor = if (cur) Color(0xFF1F7A43) else Color(0xFF2F7BFF))) { Text(name) }
                }
                Text("Décodeurs", color = ScrLabel, fontSize = 12.sp)
                RadioStatus.SWITCHABLE.chunked(4).forEachIndexed { row, names ->
                    Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                        names.forEachIndexed { j, name ->
                            val k = row * 4 + j
                            OutlinedButton(onClick = { modes = false; scope.launch { model.messages.setMode(k) } },
                                modifier = Modifier.weight(1f),
                                contentPadding = androidx.compose.foundation.layout.PaddingValues(2.dp)) {
                                Text(name, fontSize = 11.sp, maxLines = 1,
                                    color = if (inDecoder && st.kind == k) ScrGreen else Color.White)
                            }
                        }
                    }
                }
            }
        },
        confirmButton = { OutlinedButton(onClick = { modes = false }) { Text("Fermer") } })
}
