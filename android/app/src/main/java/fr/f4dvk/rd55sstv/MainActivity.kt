package fr.f4dvk.rd55sstv

import android.Manifest
import android.content.Intent
import android.net.Uri
import android.os.Build
import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.compose.setContent
import androidx.activity.result.PickVisualMediaRequest
import androidx.activity.result.contract.ActivityResultContracts
import androidx.activity.viewModels
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.material.icons.filled.Menu
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTransformGestures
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
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.systemBarsPadding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.FilterChip
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Slider
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.material3.darkColorScheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.draw.clipToBounds
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import kotlinx.coroutines.launch

private val Navy = Color(0xFF0B1626)
private val Panel = Color(0xFF14233A)
private val Blue = Color(0xFF2F7BFF)
private val Orange = Color(0xFFFF8200)

class MainActivity : ComponentActivity() {
    private val model: MainViewModel by viewModels()

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        sharedPhoto(intent)?.let(model::open)
        setContent {
            MaterialTheme(colorScheme = darkColorScheme(primary = Blue, secondary = Orange,
                background = Navy, surface = Panel)) {
                Surface(Modifier.fillMaxSize(), color = Navy) { Tabs(model) }
            }
        }
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        sharedPhoto(intent)?.let(model::open)
    }

    /** Photo recue par « Partager » depuis la galerie. */
    private fun sharedPhoto(intent: Intent?): Uri? {
        if (intent?.action != Intent.ACTION_SEND) return null
        return if (Build.VERSION.SDK_INT >= 33) intent.getParcelableExtra(Intent.EXTRA_STREAM, Uri::class.java)
        else @Suppress("DEPRECATION") intent.getParcelableExtra(Intent.EXTRA_STREAM)
    }
}

/** Les volets dans l'ordre du menu : numéro (celui de `tab`), titre. */
private val AllTabs = listOf(
    9 to "Écran", 10 to "Canaux", 13 to "Relais", 11 to "Satellites", 12 to "HF", 0 to "Photo",
    8 to "RX SSTV", 1 to "Messages", 2 to "ADRASEC", 3 to "Carte", 4 to "Stations", 5 to "Trafic",
    7 to "Décodage", 14 to "Position", 6 to "Journal")

/** Les volets des fonctions que seul le RM-08 a (satellites, récepteur HF). */
private val Rm08Tabs = setOf(11, 12)
/** Le volet Canaux : seulement quand le poste connecté donne ses canaux par
 *  la liaison (RM-08, UV-5R Mini, RD-55 à partir du firmware du locator). */
private const val ChannelsTab = 10

/** Les volets de l'appli, sous le bandeau (poste, fréquence, connexion). */
@Composable
private fun Tabs(model: MainViewModel) {
    var tab by androidx.compose.runtime.saveable.rememberSaveable {
        androidx.compose.runtime.mutableIntStateOf(0)
    }
    // autorisations Bluetooth de la liaison des messages, puis l'action
    var pending by androidx.compose.runtime.remember {
        androidx.compose.runtime.mutableStateOf<(() -> Unit)?>(null)
    }
    val wanted = (if (Build.VERSION.SDK_INT >= 31)
        arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
    else arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)) +
        (if (Build.VERSION.SDK_INT >= 33) arrayOf(Manifest.permission.POST_NOTIFICATIONS)
         else emptyArray())
    val askMsg = rememberLauncherForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) { got ->
        // la notification est un confort : seul le Bluetooth est exigé
        if (got.filterKeys { it != Manifest.permission.POST_NOTIFICATIONS }.values.all { it })
            pending?.invoke()
        pending = null
    }

    // contenu entre la barre d'etat et les touches de navigation Android
    val linkUi by model.messages.state.collectAsStateWithLifecycle()
    val context = androidx.compose.ui.platform.LocalContext.current
    Column(Modifier.fillMaxSize().systemBarsPadding()) {
        // bandeau : titre + bouton de connexion, hors des onglets
        Row(Modifier.fillMaxWidth().padding(horizontal = 16.dp, vertical = 6.dp),
            verticalAlignment = Alignment.CenterVertically) {
            // le menu des volets, en haut à gauche : le bouton montre le volet ouvert
            val rm08 = linkUi.status.isRm08
            val hasChannels = linkUi.channels.count >= 0
            val shown = AllTabs.filter { (id, _) ->
                (rm08 || id !in Rm08Tabs) && (hasChannels || id != ChannelsTab) }
            var menu by androidx.compose.runtime.remember { androidx.compose.runtime.mutableStateOf(false) }
            Box {
                Row(Modifier.clip(RoundedCornerShape(8.dp)).background(Panel)
                        .clickable { menu = true }.padding(horizontal = 10.dp, vertical = 6.dp),
                    verticalAlignment = Alignment.CenterVertically) {
                    androidx.compose.material3.Icon(androidx.compose.material.icons.Icons.Filled.Menu,
                        "Menu", tint = Color.White)
                    Spacer(Modifier.width(8.dp))
                    Column {
                        Text(AllTabs.firstOrNull { it.first == tab }?.second ?: "", fontSize = 16.sp,
                            fontWeight = FontWeight.Bold, color = Color.White, maxLines = 1)
                        // le nom du poste connecté (son état l'annonce), celui de l'appli sinon
                        Text(if (linkUi.status.at != 0L)
                                 (if (linkUi.radio == fr.f4dvk.rd55sstv.link.RadioChoice.MINI) "UV-5R Mini"
                                  else linkUi.status.modelName)
                             else androidx.compose.ui.res.stringResource(R.string.app_name),
                            fontSize = 11.sp, color = Color(0xFF7F8FA6), maxLines = 1)
                    }
                }
                androidx.compose.material3.DropdownMenu(expanded = menu, onDismissRequest = { menu = false }) {
                    shown.forEach { (id, label) ->
                        androidx.compose.material3.DropdownMenuItem(
                            text = { Text(label, fontSize = 16.sp,
                                fontWeight = if (id == tab) FontWeight.Bold else FontWeight.Normal,
                                color = if (id == tab) Orange else Color.White) },
                            onClick = { menu = false; tab = id })
                    }
                }
            }
            val connected = linkUi.link == fr.f4dvk.rd55sstv.link.LinkState.Connected
            // fréquence + RSSI du poste, rafraîchis par les réponses de POLL ;
            // un appui sur la fréquence ouvre le pavé de saisie (télécommande)
            val freqScope = androidx.compose.runtime.rememberCoroutineScope()
            // mesurée après le bouton : sur un écran étroit c'est elle qui se
            // resserre, plus le bouton (« Connecté » passait sur quatre lignes)
            Box(Modifier.weight(1f).padding(start = 6.dp).clipToBounds(),
                contentAlignment = Alignment.CenterEnd) {
                StatusStrip(linkUi.status, connected, onSetFreq = { hz ->
                    freqScope.launch { model.messages.setMode(linkUi.status.kind, hz) }
                })
            }
            Spacer(Modifier.width(8.dp))
            val busyLink = linkUi.link is fr.f4dvk.rd55sstv.link.LinkState.Searching ||
                linkUi.link is fr.f4dvk.rd55sstv.link.LinkState.Lost
            // Connexion : d'abord le choix du poste, pour en viser un quand
            // plusieurs sont allumés
            val choice by model.choice.collectAsStateWithLifecycle()
            var pickRadio by androidx.compose.runtime.remember { androidx.compose.runtime.mutableStateOf(false) }
            Box {
            androidx.compose.material3.DropdownMenu(expanded = pickRadio, onDismissRequest = { pickRadio = false }) {
                Text("Quel poste connecter ?", color = Color(0xFF7F8FA6), fontSize = 12.sp,
                    modifier = Modifier.padding(horizontal = 12.dp, vertical = 4.dp))
                fr.f4dvk.rd55sstv.link.RadioChoice.entries.forEach { c ->
                    androidx.compose.material3.DropdownMenuItem(
                        text = { Text((if (c == choice) "✓ " else "    ") + c.label, fontSize = 16.sp,
                            color = if (c == choice) Orange else Color.White) },
                        onClick = {
                            pickRadio = false
                            model.setChoice(c)
                            pending = {
                                fr.f4dvk.rd55sstv.link.LinkService.start(context)
                                model.messages.start()
                            }
                            askMsg.launch(wanted)
                        })
                }
            }
            Button(
                onClick = {
                    if (model.messages.active) {
                        model.messages.stop()
                        fr.f4dvk.rd55sstv.link.LinkService.stop(context)
                    } else pickRadio = true
                },
                colors = ButtonDefaults.buttonColors(
                    containerColor = when {
                        connected -> Color(0xFF1F7A43)
                        busyLink -> Orange
                        else -> Blue
                    }),
                contentPadding = androidx.compose.foundation.layout.PaddingValues(horizontal = 14.dp, vertical = 8.dp),
            ) {
                Text(when {
                    connected -> "Connecté"
                    busyLink -> "Liaison…"
                    else -> "Connexion"
                }, fontWeight = FontWeight.Bold, maxLines = 1, softWrap = false)
            }
            }
        }
        // un volet qui n'existe pas sur le poste connecté laisse la place à l'écran
        val rm08 = linkUi.status.isRm08
        val gone = (!rm08 && tab in Rm08Tabs) || (tab == ChannelsTab && linkUi.channels.count < 0)
        androidx.compose.runtime.LaunchedEffect(gone) { if (gone) tab = 9 }
        // clipToBounds : la carte (vue Android) ne doit jamais peindre
        // par-dessus les onglets
        Box(Modifier.weight(1f).clipToBounds()) {
            val toMessage: (String) -> Unit = { call ->
                model.prefillTo.value = call
                tab = 1
            }
            when (if (gone) 9 else tab) {
                0 -> Screen(model)
                1 -> MessagesScreen(model)
                2 -> AdrasecScreen(model)
                3 -> MapScreen(model, toMessage)
                4 -> StationsScreen(model, toMessage)
                5 -> TrafficScreen(model)
                6 -> LogScreen(model)
                7 -> DecodeScreen(model)
                9 -> RadioScreen(model)
                10 -> ChannelsScreen(model)
                11 -> SatellitesScreen(model)
                12 -> HfScreen(model)
                13 -> RelaisScreen(model)
                14 -> PositionScreen(model)
                else -> SstvRxScreen(model)
            }
        }
    }
}

@Composable
private fun Screen(model: MainViewModel) {
    val s by model.state.collectAsStateWithLifecycle()
    val pick = rememberLauncherForActivityResult(ActivityResultContracts.PickVisualMedia()) { uri ->
        if (uri != null) model.open(uri)
    }
    // photo prise sur le moment : l'application Appareil photo l'ecrit dans un
    // fichier de l'application (aucune autorisation a demander)
    val context = androidx.compose.ui.platform.LocalContext.current
    val shot = androidx.compose.runtime.remember {
        val dir = java.io.File(context.cacheDir, "shots").apply { mkdirs() }
        androidx.core.content.FileProvider.getUriForFile(context, "fr.f4dvk.rd55sstv.files",
            java.io.File(dir, "photo.jpg"))
    }
    val camera = rememberLauncherForActivityResult(ActivityResultContracts.TakePicture()) { taken ->
        if (taken) model.open(shot)
    }
    // Bluetooth : recherche et connexion ; avant Android 12, la position, exigee pour chercher
    val wanted = if (Build.VERSION.SDK_INT >= 31)
        arrayOf(Manifest.permission.BLUETOOTH_SCAN, Manifest.permission.BLUETOOTH_CONNECT)
    else arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)
    val ask = rememberLauncherForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) { got ->
        if (got.values.all { it }) model.send()
    }

    // l'ecran reste allume pendant un envoi
    val activity = androidx.activity.compose.LocalActivity.current
    DisposableEffect(s.step.busy) {
        if (s.step.busy) activity?.window?.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        onDispose { activity?.window?.clearFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON) }
    }

    Column(
        Modifier.fillMaxSize().systemBarsPadding().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(14.dp),
    ) {
        Text("Photo SSTV", fontSize = 24.sp, fontWeight = FontWeight.Bold, color = Color.White)
        Text("Envoie une photo au poste par Bluetooth, pour son émission SSTV.",
            color = Color(0xFFB8C4D6), fontSize = 14.sp)

        // l'image telle qu'elle partira ; deux doigts pour agrandir, un pour deplacer
        Box(
            Modifier.fillMaxWidth()
                .aspectRatio(s.definition.width.toFloat() / s.definition.height)
                .clip(RoundedCornerShape(10.dp)).background(Panel)
                .pointerInput(s.hasPhoto, s.step.busy) {
                    if (s.hasPhoto && !s.step.busy) detectTransformGestures { _, pan, zoom, _ ->
                        model.gesture(pan.x / size.width, pan.y / size.height, zoom)
                    }
                },
            contentAlignment = Alignment.Center,
        ) {
            val img = s.preview
            if (img != null) Image(img.asImageBitmap(), "Image envoyée au poste",
                Modifier.fillMaxSize(), contentScale = ContentScale.FillBounds)
            else Text("Aucune photo", color = Color(0xFF7F8FA6))
        }
        if (s.hasPhoto) Text("Déplacez la photo au doigt, pincez pour agrandir.",
            color = Color(0xFF7F8FA6), fontSize = 12.sp)

        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            OutlinedButton(
                onClick = { pick.launch(PickVisualMediaRequest(ActivityResultContracts.PickVisualMedia.ImageOnly)) },
                enabled = !s.step.busy, modifier = Modifier.weight(1f),
            ) { Text("Galerie") }
            OutlinedButton(
                onClick = { runCatching { camera.launch(shot) } },
                enabled = !s.step.busy, modifier = Modifier.weight(1f),
            ) { Text("Appareil photo") }
        }

        Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
            Text("Définition", color = Color.White, fontWeight = FontWeight.SemiBold)
            Definition.entries.forEach { d ->
                FilterChip(selected = s.definition == d, onClick = { model.setDefinition(d) },
                    enabled = !s.step.busy, label = { Text(d.label) })
            }
        }

        Column {
            Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                Text("Qualité ${s.quality}", color = Color.White, fontWeight = FontWeight.SemiBold)
                if (s.jpegSize > 0) Text(
                    "%d Ko · environ %d s".format((s.jpegSize + 512) / 1024, (s.jpegSize / s.rate).coerceAtLeast(1)),
                    color = Orange)
            }
            Slider(value = s.quality.toFloat(), onValueChange = { model.setQuality(it.toInt()) },
                valueRange = 30f..90f, steps = 11, enabled = !s.step.busy)
            Text("Une qualité plus basse raccourcit le transfert ; le poste accepte 124 Ko au plus.",
                color = Color(0xFF7F8FA6), fontSize = 12.sp)
        }

        when (val step = s.step) {
            is Step.Sending -> {
                LinearProgressIndicator(progress = { step.done.toFloat() / step.total.coerceAtLeast(1) },
                    modifier = Modifier.fillMaxWidth().height(8.dp))
                Text("Envoi : %d %%  (%d / %d Ko)".format(step.done * 100L / step.total.coerceAtLeast(1),
                    step.done / 1024, (step.total + 512) / 1024) +
                    (if (step.rate > 0) "\n%d octets/s · reste %d s".format(step.rate,
                        (step.total - step.done) / step.rate) else ""), color = Color.White)
            }
            Step.Searching -> { LinearProgressIndicator(Modifier.fillMaxWidth().height(8.dp)); Text("Recherche du poste…", color = Color.White) }
            Step.Connecting -> { LinearProgressIndicator(Modifier.fillMaxWidth().height(8.dp)); Text("Connexion au poste…", color = Color.White) }
            is Step.Done -> Text(step.message, color = Color(0xFF55E08A), fontWeight = FontWeight.SemiBold)
            is Step.Failed -> Text(step.message, color = Color(0xFFFF6B5E), fontWeight = FontWeight.SemiBold)
            Step.Idle -> {}
        }

        if (s.step.busy) {
            OutlinedButton(onClick = model::cancel, modifier = Modifier.fillMaxWidth()) { Text("Annuler") }
        } else {
            Button(onClick = { ask.launch(wanted) }, enabled = s.jpegSize > 0,
                colors = ButtonDefaults.buttonColors(containerColor = Blue),
                modifier = Modifier.fillMaxWidth().height(52.dp)) {
                Text("Envoyer au poste", fontSize = 17.sp, fontWeight = FontWeight.Bold)
            }
        }

        Spacer(Modifier.height(4.dp))
        Text("Sur le poste : Service → BT → ON (le Bluetooth reste allumé tant qu'il est sur ON). " +
            "L'image se voit ensuite avec View et s'émet avec Send.",
            color = Color(0xFF7F8FA6), fontSize = 12.sp, textAlign = TextAlign.Start)
    }
}
