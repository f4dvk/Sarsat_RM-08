package fr.f4dvk.rd55sstv

import androidx.compose.foundation.background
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
import androidx.compose.material3.FilterChip
import androidx.compose.material3.FilterChipDefaults
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.SpanStyle
import androidx.compose.ui.text.buildAnnotatedString
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.withStyle
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import fr.f4dvk.rd55sstv.link.Ft8Msg
import fr.f4dvk.rd55sstv.link.HfUi
import fr.f4dvk.rd55sstv.link.LinkState
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

private val HfPanel = Color(0xFF14233A)
private val HfDim = Color(0xFF7F8FA6)
private val HfGreen = Color(0xFF55E08A)
private val HfAmber = Color(0xFFFFB340)
private val HfBlue = Color(0xFF2F7BFF)
private val HfText = Color(0xFFDDE4EE)

/**
 * Onglet HF (RM-08) : le récepteur HF du poste et ses décodeurs. Le poste
 * décode (Modes → HF, touche 3 pour le décodeur) ; l'appli montre les
 * messages FT8 / FT4 — leurs locators vont sur la carte — et le texte CW /
 * RTTY / APRS. L'image SSTV passe par l'onglet RX SSTV ; les stations APRS
 * entendues en HF arrivent aussi dans Stations, Trafic et sur la carte,
 * comme celles du VHF (« via HF »).
 */
@Composable
fun HfScreen(model: MainViewModel) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    val hf = ui.hf
    val connected = ui.link == LinkState.Connected
    DisposableEffect(Unit) {
        model.messages.watchHf(true)
        onDispose { model.messages.watchHf(false) }
    }
    // la vue suit le décodeur du poste, sauf choix de l'utilisateur
    var pick by remember { mutableIntStateOf(-1) }
    val view = if (pick >= 0) pick else if (hf.dec == 3 || hf.dec == 4 || hf.dec == 6) 1 else 0

    Column(Modifier.fillMaxSize().padding(horizontal = 12.dp)) {
        Spacer(Modifier.height(8.dp))
        Header(hf, connected, ui.status.at != 0L && ui.status.hf < 0, ui.status.at != 0L && ui.status.model != 2)
        Spacer(Modifier.height(6.dp))
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            FilterChip(selected = view == 0, onClick = { pick = 0 },
                label = { Text("FT8/FT4 (${hf.ft8.size})") }, colors = chipColors())
            FilterChip(selected = view == 1, onClick = { pick = 1 },
                label = { Text("Texte") }, colors = chipColors())
            Spacer(Modifier.weight(1f))
            OutlinedButton(onClick = { model.messages.clearHf() },
                enabled = hf.ft8.isNotEmpty() || hf.text.isNotEmpty()) { Text("Effacer") }
        }
        Spacer(Modifier.height(4.dp))
        if (view == 0) Ft8List(hf, ui.spots.size, onClearMap = { model.messages.clearSpots() })
        else TextConsole(hf)
    }
}

@Composable
private fun chipColors() = FilterChipDefaults.filterChipColors(
    selectedContainerColor = Color(0xFF1F7A43), selectedLabelColor = Color.White)

@Composable
private fun Header(hf: HfUi, connected: Boolean, oldFirmware: Boolean, notRm08: Boolean) {
    Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(8.dp)).background(HfPanel).padding(10.dp),
        verticalArrangement = Arrangement.spacedBy(3.dp)) {
        when {
            !connected -> Text("Connectez la liaison (bouton en haut).", color = HfDim, fontSize = 14.sp)
            notRm08 -> Text("Ce poste n'a pas de récepteur HF (RM-08 seulement).",
                color = HfAmber, fontSize = 14.sp)
            oldFirmware -> Text("Le firmware du poste ne connaît pas encore cet écran.",
                color = HfAmber, fontSize = 14.sp)
            !hf.open -> {
                Text("Écran HF fermé sur le poste", color = HfAmber, fontSize = 15.sp,
                    fontWeight = FontWeight.Bold)
                Text("Sur le poste : Modes → HF, puis la touche 3 pour choisir le décodeur " +
                    "(FT8, FT4, SSTV, CW, RTTY, APRS).", color = HfDim, fontSize = 12.sp)
            }
            else -> {
                Row(verticalAlignment = Alignment.Bottom) {
                    Text("%,.2f".format(Locale.FRANCE, hf.hz / 1000.0), color = Color.White,
                        fontSize = 22.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
                    Text(" kHz  ", color = HfDim, fontSize = 13.sp)
                    Text(hf.modeName, color = HfBlue, fontSize = 15.sp, fontWeight = FontWeight.Bold)
                }
                val dec = when (hf.dec) {
                    0 -> "aucun décodeur (touche 3 du poste)"
                    1, 5 -> hf.decName + " · horloge " + when (hf.clock) {
                        2 -> "GPS"; 1 -> "manuelle"; else -> "à régler (0 sur un créneau :00 :15 :30 :45)" }
                    2 -> "SSTV : l'image arrive dans l'onglet RX SSTV"
                    else -> hf.decName + if (hf.status.isNotBlank()) " · " + hf.status else ""
                }
                Text(dec, color = if (hf.dec == 0) HfDim else HfGreen, fontSize = 13.sp)
            }
        }
    }
}

@Composable
private fun Ft8List(hf: HfUi, spots: Int, onClearMap: () -> Unit) {
    val utc = remember { SimpleDateFormat("HH:mm:ss", Locale.FRANCE).apply {
        timeZone = java.util.TimeZone.getTimeZone("UTC") } }
    val local = remember { SimpleDateFormat("HH:mm:ss", Locale.FRANCE) }
    Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
        Text(if (spots == 0) "Les locators entendus vont sur la carte."
             else "$spots station(s) FT8/FT4 sur la carte",
            color = HfDim, fontSize = 12.sp, modifier = Modifier.weight(1f))
        if (spots > 0)
            OutlinedButton(onClick = onClearMap) { Text("Vider la carte", fontSize = 12.sp) }
    }
    Spacer(Modifier.height(4.dp))
    if (hf.ft8.isEmpty()) {
        Box(Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
            Text("Aucun message FT8 / FT4 pour l'instant.", color = HfDim, fontSize = 14.sp)
        }
        return
    }
    Text("UTC        dB   dt    Hz  message", color = HfDim, fontSize = 11.sp,
        fontFamily = FontFamily.Monospace)
    LazyColumn(Modifier.fillMaxSize()) {
        items(hf.ft8, key = { it.uid }) { m -> Ft8Row(m, utc, local) }
    }
}

@Composable
private fun Ft8Row(m: Ft8Msg, utc: SimpleDateFormat, local: SimpleDateFormat) {
    val time = if (m.sod >= 0) utc.format(Date(m.sod * 1000)) else local.format(Date(m.at))
    val cq = m.text.startsWith("CQ ")
    val grid = m.grid?.second
    val line = buildAnnotatedString {
        withStyle(SpanStyle(color = HfAmber)) { append(time) }
        withStyle(SpanStyle(color = HfDim)) {
            append(" %4d %4.1f %5d  ".format(m.snr, m.dt / 10.0, m.hz))
        }
        val body = if (grid != null) m.text.removeSuffix(grid) else m.text
        withStyle(SpanStyle(color = if (cq) HfGreen else HfText,
            fontWeight = if (cq) FontWeight.Bold else FontWeight.Normal)) { append(body) }
        if (grid != null) withStyle(SpanStyle(color = HfBlue, fontWeight = FontWeight.Bold)) { append(grid) }
    }
    Text(line, fontFamily = FontFamily.Monospace, fontSize = 12.sp, maxLines = 1,
        modifier = Modifier.fillMaxWidth().padding(vertical = 2.dp))
}

@Composable
private fun TextConsole(hf: HfUi) {
    val scroll = rememberScrollState()
    LaunchedEffect(hf.text.length) { scroll.animateScrollTo(scroll.maxValue) }
    Box(Modifier.fillMaxSize().padding(bottom = 8.dp).clip(RoundedCornerShape(8.dp))
        .background(Color(0xFF070D16)).padding(10.dp)) {
        if (hf.text.isBlank())
            Text("Le texte décodé par le poste (CW, RTTY, trames APRS) s'affiche ici.",
                color = HfDim, fontSize = 13.sp)
        else
            Text(hf.text, color = HfGreen, fontFamily = FontFamily.Monospace, fontSize = 15.sp,
                modifier = Modifier.fillMaxWidth().verticalScroll(scroll))
        Spacer(Modifier.width(1.dp))
    }
}
