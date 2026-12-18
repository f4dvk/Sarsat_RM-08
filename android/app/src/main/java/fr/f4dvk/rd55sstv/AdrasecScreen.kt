package fr.f4dvk.rd55sstv

import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.systemBarsPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.FilterChip
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import fr.f4dvk.rd55sstv.link.LinkState
import kotlinx.coroutines.launch

private val Panel = Color(0xFF14233A)
private val Orange = Color(0xFFFF8200)
private val Dim = Color(0xFF7F8FA6)
private val Green = Color(0xFF55E08A)
private val Red = Color(0xFFFF6B5E)

/**
 * Onglet ADRASEC : le report de la balise 121,5 MHz (force du signal et cap)
 * et l'envoi de la position de la dernière balise 406 décodée, vers le
 * destinataire des reports du poste (MsgTo). Le poste émet, relance et
 * surveille l'ack ; l'état revient ici, coupure ou pas.
 */
@Composable
fun AdrasecScreen(model: MainViewModel) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    val scope = rememberCoroutineScope()
    val connected = ui.link == LinkState.Connected

    var sig by rememberSaveable { mutableStateOf(5) }
    var dir by rememberSaveable { mutableStateOf("") }

    Column(
        Modifier.fillMaxSize().systemBarsPadding().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(14.dp),
    ) {
        Text("ADRASEC", fontSize = 24.sp, fontWeight = FontWeight.Bold, color = Color.White)
        Text("Reports vers le PCT, émis et suivis par le poste (destinataire : son réglage MsgTo).",
            color = Color(0xFFB8C4D6), fontSize = 14.sp)

        if (!connected) Text(
            "Liaison coupée : activez-la dans l'onglet Messages (et Service → BT → ON sur le poste).",
            color = Orange, fontSize = 13.sp)

        // etat de l'ack, tenu par le poste
        Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp)).background(Panel).padding(12.dp)) {
            Text("Dernier envoi", color = Color.White, fontWeight = FontWeight.SemiBold)
            Text(ui.ack.label, color = when (ui.ack.state) {
                2 -> Green; 3 -> Red; 1 -> Orange; else -> Dim
            }, fontSize = 14.sp)
            if (ui.note.isNotEmpty()) Text(ui.note, color = Red, fontSize = 12.sp)
        }

        // report 121,5 MHz
        Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("Report balise 121,5 MHz", color = Color.White, fontWeight = FontWeight.SemiBold)
            Text("Signal 0 = balise non entendue : le report part aussitôt, cap « KO ».",
                color = Dim, fontSize = 12.sp)
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                (0..4).forEach { v ->
                    FilterChip(selected = sig == v, onClick = { sig = v },
                        label = { Text("$v") }, modifier = Modifier.weight(1f))
                }
            }
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                (5..9).forEach { v ->
                    FilterChip(selected = sig == v, onClick = { sig = v },
                        label = { Text("$v") }, modifier = Modifier.weight(1f))
                }
            }
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp),
                verticalAlignment = Alignment.CenterVertically) {
                OutlinedTextField(value = dir, onValueChange = { v ->
                    dir = v.filter { it.isDigit() }.take(3)
                }, label = { Text("Cap 0-359") }, singleLine = true,
                    enabled = sig != 0, modifier = Modifier.weight(1f))
                Button(onClick = {
                    scope.launch { model.messages.sendReport(sig, dir.toIntOrNull() ?: 0) }
                }, enabled = connected && (sig == 0 || (dir.toIntOrNull() ?: -1) in 0..359),
                    colors = ButtonDefaults.buttonColors(containerColor = Orange),
                    modifier = Modifier.height(52.dp)) {
                    Text("Report", fontWeight = FontWeight.Bold)
                }
            }
        }

        // position de la derniere balise 406 decodee par le poste
        Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("Balise 406 MHz", color = Color.White, fontWeight = FontWeight.SemiBold)
            Text("Envoie l'identifiant et la position de la dernière balise décodée par le poste " +
                "(SARSAT <hex> <lat lon> c<pays>).", color = Dim, fontSize = 12.sp)
            OutlinedButton(onClick = { scope.launch { model.messages.sendSarsat() } },
                enabled = connected, modifier = Modifier.fillMaxWidth().height(52.dp)) {
                Text("Envoyer la position SARSAT")
            }
        }

        Text("Trois émissions à 30 s d'intervalle sur le canal APRS, écoute de l'ack pendant " +
            "5 minutes. Le poste doit rester à l'écoute du canal APRS pour entendre l'ack.",
            color = Dim, fontSize = 12.sp)
    }
}
