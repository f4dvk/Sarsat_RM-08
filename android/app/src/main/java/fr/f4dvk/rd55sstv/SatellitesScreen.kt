package fr.f4dvk.rd55sstv

import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.Button
import androidx.compose.material3.Checkbox
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.FilterChip
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Switch
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateListOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import fr.f4dvk.rd55sstv.link.LinkState
import fr.f4dvk.rd55sstv.sat.SatData
import fr.f4dvk.rd55sstv.sat.SatEntry
import fr.f4dvk.rd55sstv.sat.SatTx
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.roundToLong

private val SatPanel = Color(0xFF14233A)
private val SatGreen = Color(0xFF55E08A)
private val SatAmber = Color(0xFFFFB340)
private val SatRed = Color(0xFFFF6B5E)
private val SatLabel = Color(0xFF8FA0B8)

private fun age(ms: Long): String {
    if (ms <= 0L) return "jamais"
    val m = (System.currentTimeMillis() - ms) / 60_000
    return when {
        m < 2 -> "à l'instant"
        m < 60 -> "il y a $m min"
        m < 48 * 60 -> "il y a ${m / 60} h"
        else -> "il y a ${m / 1440} j"
    }
}

private fun mhz(hz: Long): String = if (hz <= 0L) "" else "%.4f".format(Locale.US, hz / 1e6).trimEnd('0').let {
    if (it.endsWith('.')) it + "0" else it
}

private fun txSummary(t: SatTx): String {
    val sb = StringBuilder("↓").append(mhz(t.downHz))
    if (t.upHz != 0L) sb.append("  ↑").append(mhz(t.upHz))
    sb.append("  ").append(SatData.MODE_NAMES.getOrElse(t.mode) { "?" })
    if (t.ctcss != 0) sb.append(" %.1f".format(Locale.US, t.ctcss / 10.0))
    if (t.label.isNotEmpty()) sb.append("  ").append(t.label)
    return sb.toString()
}

/**
 * Onglet Satellites (RM-08) : les satellites amateurs, leurs éléments
 * (CelesTrak) et fréquences (SatNOGS) téléchargés d'office, le choix de ceux
 * qui vont au poste et leurs fréquences modifiables, l'envoi de la table.
 */
@Composable
fun SatellitesScreen(model: MainViewModel) {
    val s by model.sats.ui.collectAsStateWithLifecycle()
    val link by model.messages.state.collectAsStateWithLifecycle()
    val step by model.satStep.collectAsStateWithLifecycle()
    var filter by rememberSaveable { mutableStateOf("") }
    var onlySel by rememberSaveable { mutableStateOf(true) }
    var open by rememberSaveable { mutableStateOf(-1) }

    LaunchedEffect(Unit) { model.sats.refresh() }

    val list = s.entries.filter { e ->
        (!onlySel || e.selected) && (filter.isBlank() ||
            e.short.contains(filter, true) || e.tle.name.contains(filter, true) ||
            e.norad.toString() == filter.trim())
    }

    LazyColumn(Modifier.fillMaxSize(), contentPadding = PaddingValues(12.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp)) {
        item { Header(model, s, link, step) }
        item {
            Column(verticalArrangement = Arrangement.spacedBy(6.dp)) {
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    FilterChip(selected = onlySel, onClick = { onlySel = true },
                        label = { Text("Choisis (${s.selected}/${SatData.MAX_SATS})") })
                    FilterChip(selected = !onlySel, onClick = { onlySel = false },
                        label = { Text("Tous (${s.entries.size})") })
                }
                OutlinedTextField(value = filter, onValueChange = { filter = it }, singleLine = true,
                    label = { Text("Chercher (nom ou numéro NORAD)") }, modifier = Modifier.fillMaxWidth())
            }
        }
        items(list, key = { it.norad }) { e ->
            SatRow(model, e, open == e.norad) { open = if (open == e.norad) -1 else e.norad }
        }
        item {
            Text("Éléments képlériens : CelesTrak (groupe amateur) et AMSAT, le plus récent des deux, " +
                "mis à jour toutes les 12 h. " +
                "Fréquences : SatNOGS DB (CC BY-SA 4.0), chaque semaine. Vos choix et vos fréquences " +
                "passent avant SatNOGS.", color = SatLabel, fontSize = 12.sp)
        }
    }
}

@Composable
private fun Header(model: MainViewModel, s: fr.f4dvk.rd55sstv.sat.SatUi,
                   link: fr.f4dvk.rd55sstv.link.MsgUi, step: Step) {
    val fmt = remember { SimpleDateFormat("dd/MM HH:mm", Locale.FRANCE) }
    Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp)).background(SatPanel).padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(6.dp)) {
        Text("Satellites", color = Color.White, fontSize = 17.sp, fontWeight = FontWeight.Bold)
        Text("Éléments ${age(s.tleAt)} · fréquences ${age(s.txAt)}", color = SatLabel, fontSize = 13.sp)
        if (s.downloading) {
            LinearProgressIndicator(Modifier.fillMaxWidth().height(4.dp))
            Text("Téléchargement de CelesTrak et SatNOGS…", color = Color.White, fontSize = 13.sp)
        }
        if (s.error.isNotEmpty()) Text(s.error, color = SatRed, fontSize = 13.sp)
        if (s.warn.isNotEmpty()) Text(s.warn + " : les autres sources ou les données d'avant servent.",
            color = SatAmber, fontSize = 13.sp)

        // la table du poste
        val st = link.status
        val connected = link.link == LinkState.Connected && st.at != 0L
        val (txt, col) = when {
            !connected -> (if (s.auto) "Poste non connecté : la table partira à la connexion."
                           else "Poste non connecté.") to SatLabel
            st.model != 2 -> "Les satellites sont pour le RM-08." to SatLabel
            st.sats < 0 -> "Le firmware du poste ne connaît pas les satellites : mettez-le à jour." to SatAmber
            st.sats == 0 -> "Poste : aucun satellite." to SatAmber
            st.satMade == s.made -> "Poste : ${st.sats} satellites, à jour (table du ${fmt.format(Date(st.satMade * 1000))})." to SatGreen
            else -> "Poste : ${st.sats} satellites, table du ${fmt.format(Date(st.satMade * 1000))} : pas la dernière." to SatAmber
        }
        Text(txt, color = col, fontSize = 13.sp)
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text("Mettre le poste à jour tout seul", color = Color.White, fontSize = 14.sp,
                modifier = Modifier.weight(1f))
            Switch(checked = s.auto, onCheckedChange = { model.sats.setAuto(it) })
        }
        when (step) {
            is Step.Sending -> {
                LinearProgressIndicator(progress = { step.done.toFloat() / step.total.coerceAtLeast(1) },
                    modifier = Modifier.fillMaxWidth().height(6.dp))
                Text("Envoi : %d %%".format(step.done * 100L / step.total.coerceAtLeast(1)),
                    color = Color.White, fontSize = 13.sp)
            }
            Step.Searching, Step.Connecting -> LinearProgressIndicator(Modifier.fillMaxWidth().height(6.dp))
            is Step.Done -> Text(step.message, color = SatGreen, fontSize = 13.sp, fontWeight = FontWeight.SemiBold)
            is Step.Failed -> Text(step.message, color = SatRed, fontSize = 13.sp, fontWeight = FontWeight.SemiBold)
            Step.Idle -> {}
        }
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedButton(onClick = { model.sats.clearError(); model.refreshSatellites() },
                enabled = !s.downloading, modifier = Modifier.weight(1f)) { Text("Télécharger") }
            if (step.busy) {
                OutlinedButton(onClick = model::cancelSatellites, modifier = Modifier.weight(1f)) { Text("Annuler") }
            } else {
                Button(onClick = { model.dismissSatellites(); model.sendSatellites() },
                    enabled = s.selected > 0 && connected && st.model == 2 && st.sats >= 0,
                    modifier = Modifier.weight(1f)) { Text("Envoyer (${s.selected})") }
            }
        }
    }
}

@Composable
private fun SatRow(model: MainViewModel, e: SatEntry, expanded: Boolean, toggle: () -> Unit) {
    Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(8.dp)).background(SatPanel)) {
        Row(Modifier.fillMaxWidth().clickable(onClick = toggle).padding(end = 10.dp),
            verticalAlignment = Alignment.CenterVertically) {
            Checkbox(checked = e.selected, enabled = e.txs.isNotEmpty() || e.selected,
                onCheckedChange = { model.sats.setSelected(e.norad, it) })
            Column(Modifier.weight(1f).padding(vertical = 6.dp)) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Text(e.short, color = Color.White, fontSize = 15.sp, fontWeight = FontWeight.SemiBold)
                    Spacer(Modifier.width(8.dp))
                    Text("${e.norad}" + if (e.edited) "  · modifié" else "", color = SatLabel, fontSize = 12.sp)
                }
                Text(if (e.txs.isEmpty()) "aucune fréquence reçue par le poste"
                     else txSummary(e.txs[0]) + if (e.txs.size > 1) "  · +${e.txs.size - 1}" else "",
                    color = if (e.txs.isEmpty()) SatLabel else Color(0xFFC8D4E6), fontSize = 12.sp, maxLines = 1)
            }
            Text(if (expanded) "▾" else "▸", color = SatLabel, fontSize = 18.sp)
        }
        if (expanded) Editor(model, e)
    }
}

/** Une ligne de l'éditeur : les champs tels que tapés. */
private class TxEdit(t: SatTx) {
    var label by mutableStateOf(t.label)
    var down by mutableStateOf(mhz(t.downHz))
    var up by mutableStateOf(mhz(t.upHz))
    var tone by mutableStateOf(if (t.ctcss != 0) "%.1f".format(Locale.US, t.ctcss / 10.0) else "")
    var mode by mutableStateOf(t.mode)
    var narrow by mutableStateOf(t.narrow)

    private fun hz(s: String): Long? {
        val v = s.trim().replace(',', '.')
        if (v.isEmpty()) return 0L
        return v.toDoubleOrNull()?.let { (it * 1e6).roundToLong() }
    }

    /** L'émetteur, ou le message de ce qui ne va pas. */
    fun parse(): Pair<SatTx?, String> {
        val d = hz(down) ?: return null to "descente illisible"
        if (!SatData.receivable(d)) return null to "descente hors de 108-660 MHz"
        val u = hz(up) ?: return null to "montée illisible"
        if (u != 0L && !SatData.transmittable(u)) return null to "montée hors de 136-174 / 400-520 MHz"
        val tv = tone.trim().replace(',', '.')
        val c = if (tv.isEmpty()) 0 else ((tv.toDoubleOrNull() ?: return null to "CTCSS illisible") * 10 + 0.5).toInt()
        if (c != 0 && c !in 600..2600) return null to "CTCSS hors de 60-260 Hz"
        return SatTx(d, u, c, mode, narrow, label.trim().take(12)) to ""
    }
}

@Composable
private fun Editor(model: MainViewModel, e: SatEntry) {
    val rows = remember(e.norad, e.txs) { mutableStateListOf<TxEdit>().apply { e.txs.forEach { add(TxEdit(it)) } } }
    var msg by remember(e.norad) { mutableStateOf("") }
    Column(Modifier.fillMaxWidth().padding(horizontal = 10.dp).padding(bottom = 10.dp),
        verticalArrangement = Arrangement.spacedBy(6.dp)) {
        Text(e.tle.name, color = SatLabel, fontSize = 12.sp)
        rows.forEachIndexed { i, r ->
            Column(Modifier.fillMaxWidth().clip(RoundedCornerShape(6.dp)).background(Color(0xFF0E1A2C)).padding(8.dp),
                verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Row(verticalAlignment = Alignment.CenterVertically) {
                    OutlinedTextField(value = r.label, onValueChange = { r.label = it.take(12) }, singleLine = true,
                        label = { Text("Nom") }, modifier = Modifier.weight(1f))
                    Spacer(Modifier.width(6.dp))
                    var menu by remember { mutableStateOf(false) }
                    TextButton(onClick = { menu = true }) { Text(SatData.MODE_NAMES.getOrElse(r.mode) { "?" }) }
                    DropdownMenu(expanded = menu, onDismissRequest = { menu = false }) {
                        SatData.MODE_NAMES.forEachIndexed { k, n ->
                            DropdownMenuItem(text = { Text(n) }, onClick = { r.mode = k; menu = false })
                        }
                    }
                }
                Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    val num = KeyboardOptions(keyboardType = KeyboardType.Decimal)
                    OutlinedTextField(value = r.down, onValueChange = { r.down = it }, singleLine = true,
                        label = { Text("↓ MHz") }, keyboardOptions = num, modifier = Modifier.weight(1.2f))
                    OutlinedTextField(value = r.up, onValueChange = { r.up = it }, singleLine = true,
                        label = { Text("↑ MHz") }, keyboardOptions = num, modifier = Modifier.weight(1.2f))
                    OutlinedTextField(value = r.tone, onValueChange = { r.tone = it }, singleLine = true,
                        label = { Text("CTCSS") }, keyboardOptions = num, modifier = Modifier.weight(0.9f))
                }
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Checkbox(checked = r.narrow, onCheckedChange = { r.narrow = it })
                    Text("12,5 kHz", color = Color.White, fontSize = 13.sp, modifier = Modifier.weight(1f))
                    TextButton(onClick = { rows.removeAt(i) }) { Text("Retirer", color = SatRed) }
                }
            }
        }
        // ce que SatNOGS donne d'autre
        val others = e.satnogs.filter { t -> e.txs.none { it.downHz == t.downHz && it.upHz == t.upHz && it.mode == t.mode } }
        if (others.isNotEmpty() && rows.size < SatData.MAX_TX) {
            Text("Autres fréquences de SatNOGS :", color = SatLabel, fontSize = 12.sp)
            others.take(8).forEach { t ->
                Row(Modifier.fillMaxWidth().clickable { if (rows.size < SatData.MAX_TX) rows.add(TxEdit(t)) },
                    verticalAlignment = Alignment.CenterVertically) {
                    Text("+", color = SatGreen, fontSize = 16.sp, modifier = Modifier.padding(horizontal = 6.dp))
                    Text(txSummary(t), color = Color(0xFFC8D4E6), fontSize = 12.sp, maxLines = 1)
                }
            }
        }
        if (msg.isNotEmpty()) Text(msg, color = SatRed, fontSize = 13.sp)
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            if (rows.size < SatData.MAX_TX)
                OutlinedButton(onClick = { rows.add(TxEdit(SatTx(0))) }) { Text("Ajouter") }
            Button(onClick = {
                val out = ArrayList<SatTx>()
                for ((i, r) in rows.withIndex()) {
                    val (t, err) = r.parse()
                    if (t == null) { msg = "Fréquence ${i + 1} : $err."; return@Button }
                    out += t
                }
                msg = ""
                model.sats.setTxs(e.norad, out)
            }) { Text("Enregistrer") }
            if (e.edited) TextButton(onClick = { msg = ""; model.sats.setTxs(e.norad, null) }) { Text("SatNOGS") }
        }
    }
}
