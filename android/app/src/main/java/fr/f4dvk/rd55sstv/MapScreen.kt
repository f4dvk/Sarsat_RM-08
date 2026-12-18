package fr.f4dvk.rd55sstv

import android.content.Context
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Paint
import android.graphics.Rect
import android.graphics.drawable.BitmapDrawable
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.text.SpanStyle
import androidx.compose.ui.text.buildAnnotatedString
import androidx.compose.ui.text.withStyle
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.lifecycle.compose.collectAsStateWithLifecycle
import fr.f4dvk.rd55sstv.link.Ft8Spot
import fr.f4dvk.rd55sstv.link.Station
import org.osmdroid.config.Configuration
import org.osmdroid.tileprovider.tilesource.TileSourceFactory
import org.osmdroid.util.GeoPoint
import org.osmdroid.views.MapView
import org.osmdroid.views.overlay.Marker
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

private val Panel = Color(0xFF14233A)
private val Blue = Color(0xFF2F7BFF)
private val Dim = Color(0xFF7F8FA6)

/*
 * Vrais symboles APRS (jeu "aprs-symbols" de Heikki Hannikainen OH7LZB, celui
 * d'aprs.fi et de la plupart des logiciels APRS, librement redistribué). Trois
 * planches 64x64 dans les assets : table primaire ('/'), table alternative
 * ('\\') et glyphes de recouvrement. Chaque planche fait 16 colonnes x 6
 * lignes ; l'index d'un symbole est code-'!' (0x21..0x7E), rangé ligne par
 * ligne. Un symbole à recouvrement (table = chiffre/lettre) superpose le
 * glyphe correspondant de la 3e planche.
 */
private object AprsSymbols {
    private const val CELL = 64
    private const val COLS = 16
    private var primary: Bitmap? = null
    private var alternate: Bitmap? = null
    private var overlay: Bitmap? = null
    private var loaded = false
    private val cache = HashMap<Int, Bitmap>()

    private fun load(ctx: Context) {
        if (loaded) return
        loaded = true
        fun sheet(name: String): Bitmap? = runCatching {
            ctx.assets.open("aprs/$name").use { BitmapFactory.decodeStream(it) }
        }.getOrNull()
        primary   = sheet("aprs-symbols-64-0.png")
        alternate = sheet("aprs-symbols-64-1.png")
        overlay   = sheet("aprs-symbols-64-2.png")
    }

    private fun cellRect(code: Char): Rect? {
        val idx = code.code - '!'.code
        if (idx < 0 || idx >= COLS * 6) return null
        val col = idx % COLS; val row = idx / COLS
        return Rect(col * CELL, row * CELL, (col + 1) * CELL, (row + 1) * CELL)
    }

    /** Marqueur du symbole (table, code) rendu à `px` pixels de côté. */
    fun icon(ctx: Context, table: Char, code: Char, px: Int): Bitmap {
        load(ctx)
        val key = (table.code shl 20) or (code.code shl 12) or (px and 0xFFF)
        cache[key]?.let { return it }

        val out = Bitmap.createBitmap(px, px, Bitmap.Config.ARGB_8888)
        val c = Canvas(out)
        val p = Paint(Paint.ANTI_ALIAS_FLAG or Paint.FILTER_BITMAP_FLAG)
        val dst = Rect(0, 0, px, px)

        val base = if (table == '/') primary else alternate
        val src = cellRect(code)
        if (base != null && src != null) {
            c.drawBitmap(base, src, dst, p)
            // symbole à recouvrement : la table porte un chiffre/lettre, dont
            // le glyphe se superpose (étoile numérotée, antenne surchargée…)
            if (table != '/' && table != '\\') {
                val ov = overlay
                val ovr = cellRect(table)
                if (ov != null && ovr != null) c.drawBitmap(ov, ovr, dst, p)
            }
        } else {
            // planches absentes ou code hors table : pastille neutre de repli
            p.color = 0xFF546E7A.toInt()
            c.drawCircle(px / 2f, px / 2f, px / 2f - 1f, p)
        }
        cache[key] = out
        return out
    }
}

/**
 * Marqueur = symbole APRS avec l'indicatif en dessous (texte blanc cerné de
 * sombre pour rester lisible sur la carte). Renvoie le bitmap et l'ancre
 * verticale (fraction) pour que le CENTRE DU SYMBOLE tombe sur le point.
 */
private fun markerBitmap(ctx: Context, table: Char, code: Char, px: Int, label: String): Pair<Bitmap, Float> {
    val sym = AprsSymbols.icon(ctx, table, code, px)
    val p = Paint(Paint.ANTI_ALIAS_FLAG)
    p.textSize = px * 0.44f                        // étiquette façon aprs.fi
    p.typeface = android.graphics.Typeface.DEFAULT
    p.textAlign = Paint.Align.CENTER
    val tw = p.measureText(label)
    val padX = p.textSize * 0.4f
    val boxW = tw + 2 * padX
    val boxH = p.textSize * 1.35f
    val gap = px * 0.10f
    val w = maxOf(px.toFloat(), boxW).toInt()
    val boxTop = px + gap
    val h = (boxTop + boxH).toInt() + 1
    val out = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
    val c = Canvas(out)
    c.drawBitmap(sym, ((w - px) / 2f), 0f, null)
    // petite étiquette : pastille sombre semi-transparente, indicatif clair
    val bx = (w - boxW) / 2f
    p.color = 0xD90E1626.toInt()
    c.drawRoundRect(bx, boxTop, bx + boxW, boxTop + boxH, boxH * 0.28f, boxH * 0.28f, p)
    val fm = p.fontMetrics
    val baseY = boxTop + boxH / 2f - (fm.ascent + fm.descent) / 2f
    p.color = android.graphics.Color.WHITE
    c.drawText(label, w / 2f, baseY, p)
    return out to (px / 2f) / h
}

/** Couleur d'une station FT8 selon son SNR : vert fort, ambre moyen, rouge faible. */
private fun ft8Color(snr: Int): Int = when {
    snr >= -5 -> 0xFF55E08A.toInt()
    snr >= -15 -> 0xFFFFB340.toInt()
    else -> 0xFFFF6B5E.toInt()
}

/**
 * Marqueur d'une station FT8 : un losange (le centre de son carré locator,
 * pas sa position exacte) dans la couleur de son SNR, l'indicatif et le
 * locator dessous. Renvoie le bitmap et l'ancre verticale du losange.
 */
private val ft8Cache = object : LinkedHashMap<String, Pair<Bitmap, Float>>(64, 0.75f, true) {
    override fun removeEldestEntry(e: MutableMap.MutableEntry<String, Pair<Bitmap, Float>>) = size > 800
}

private fun ft8MarkerBitmap(px: Int, label: String, color: Int): Pair<Bitmap, Float> =
    ft8Cache.getOrPut("$px|$color|$label") { ft8MarkerDraw(px, label, color) }

private fun ft8MarkerDraw(px: Int, label: String, color: Int): Pair<Bitmap, Float> {
    val p = Paint(Paint.ANTI_ALIAS_FLAG)
    p.textSize = px * 0.5f
    p.textAlign = Paint.Align.CENTER
    val tw = p.measureText(label)
    val padX = p.textSize * 0.4f
    val boxW = tw + 2 * padX
    val boxH = p.textSize * 1.35f
    val gap = px * 0.12f
    val w = maxOf(px.toFloat(), boxW).toInt()
    val boxTop = px + gap
    val h = (boxTop + boxH).toInt() + 1
    val out = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
    val c = Canvas(out)
    val cx = w / 2f; val r = px / 2f - 1f
    val path = android.graphics.Path().apply {
        moveTo(cx, 1f); lineTo(cx + r, r + 1f); lineTo(cx, 2 * r + 1f); lineTo(cx - r, r + 1f); close()
    }
    p.style = Paint.Style.FILL; p.color = color
    c.drawPath(path, p)
    p.style = Paint.Style.STROKE; p.strokeWidth = px * 0.08f; p.color = 0xFF0E1626.toInt()
    c.drawPath(path, p)
    p.style = Paint.Style.FILL
    val bx = (w - boxW) / 2f
    p.color = 0xD90E1626.toInt()
    c.drawRoundRect(bx, boxTop, bx + boxW, boxTop + boxH, boxH * 0.28f, boxH * 0.28f, p)
    val fm = p.fontMetrics
    p.color = color
    c.drawText(label, w / 2f, boxTop + boxH / 2f - (fm.ascent + fm.descent) / 2f, p)
    return out to (r + 1f) / h
}

/* Les marqueurs des relais : un pylône (treillis, ondes en tête) au-dessus de
 * l'étiquette ; le pied du pylône est sur la position. */
private val relaisCache = object : LinkedHashMap<String, Pair<Bitmap, Float>>(64, 0.75f, true) {
    override fun removeEldestEntry(e: MutableMap.MutableEntry<String, Pair<Bitmap, Float>>) = size > 400
}

private fun relaisMarkerBitmap(px: Int, label: String, color: Int): Pair<Bitmap, Float> =
    relaisCache.getOrPut("$px|$color|$label") {
        val p = Paint(Paint.ANTI_ALIAS_FLAG)
        p.textSize = px * 0.42f
        p.textAlign = Paint.Align.CENTER
        val padX = p.textSize * 0.4f
        val boxW = p.measureText(label) + 2 * padX
        val boxH = p.textSize * 1.35f
        val gap = px * 0.08f
        val w = maxOf(px.toFloat(), boxW).toInt()
        val h = (px + gap + boxH).toInt() + 1
        val out = Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888)
        val c = Canvas(out)
        val cx = w / 2f
        val top = px * 0.30f; val foot = px - 1f
        val half = px * 0.26f                       // demi-largeur du pied
        val dark = 0xFF0E1626.toInt()
        fun x(t: Float, side: Int) = cx + side * half * t          // t : 0 en tête, 1 au pied
        fun y(t: Float) = top + (foot - top) * t
        // deux passes : un contour sombre épais, puis le trait de couleur
        for (pass in 0..1) {
            p.style = Paint.Style.STROKE
            p.strokeCap = Paint.Cap.ROUND
            p.strokeWidth = if (pass == 0) px * 0.17f else px * 0.075f
            p.color = if (pass == 0) dark else color
            c.drawLine(cx, top, x(1f, -1), foot, p)                // montants
            c.drawLine(cx, top, x(1f, 1), foot, p)
            for (t in floatArrayOf(0.4f, 0.7f)) c.drawLine(x(t, -1), y(t), x(t, 1), y(t), p)   // traverses
            c.drawLine(x(0.4f, -1), y(0.4f), x(0.7f, 1), y(0.7f), p)                           // croisillons
            c.drawLine(x(0.4f, 1), y(0.4f), x(0.7f, -1), y(0.7f), p)
            c.drawLine(x(0.7f, -1), y(0.7f), x(1f, 1), foot, p)
            c.drawLine(x(0.7f, 1), y(0.7f), x(1f, -1), foot, p)
            c.drawLine(cx, top, cx, px * 0.12f, p)                 // antenne
            // ondes de part et d'autre de la tête, d'un trait plus fin que le treillis
            p.strokeWidth = if (pass == 0) px * 0.11f else px * 0.05f
            for ((r, sweep) in listOf(px * 0.22f to 64f, px * 0.36f to 56f)) {
                val box = android.graphics.RectF(cx - r, px * 0.16f - r, cx + r, px * 0.16f + r)
                c.drawArc(box, -sweep / 2f, sweep, false, p)
                c.drawArc(box, 180f - sweep / 2f, sweep, false, p)
            }
        }
        p.style = Paint.Style.FILL
        val boxTop = px + gap
        val bx = (w - boxW) / 2f
        p.color = 0xD90E1626.toInt()
        c.drawRoundRect(bx, boxTop, bx + boxW, boxTop + boxH, boxH * 0.28f, boxH * 0.28f, p)
        val fm = p.fontMetrics
        p.color = color
        c.drawText(label, w / 2f, boxTop + boxH / 2f - (fm.ascent + fm.descent) / 2f, p)
        out to foot / h
    }

/** Le point de notre position : un disque bleu cerclé de blanc. */
private var meDot: Bitmap? = null
private fun meBitmap(px: Int): Bitmap = meDot?.takeIf { it.width == px } ?: Bitmap.createBitmap(
    px, px, Bitmap.Config.ARGB_8888).also { b ->
    val c = Canvas(b); val p = Paint(Paint.ANTI_ALIAS_FLAG); val r = px / 2f
    p.color = 0x402F7BFF; c.drawCircle(r, r, r, p)
    p.color = 0xFFFFFFFF.toInt(); c.drawCircle(r, r, r * 0.55f, p)
    p.color = 0xFF2F7BFF.toInt(); c.drawCircle(r, r, r * 0.42f, p)
    meDot = b
}

/**
 * Onglet Carte : toutes les stations APRS entendues par le poste, poussées
 * par Bluetooth, et les stations FT8 de l'écran HF du RM-08 au centre de
 * leur carré locator. Un appui sur un marqueur ouvre sa fiche (chemin, trame)
 * avec l'envoi d'un message vers cet indicatif.
 */
@Composable
fun MapScreen(model: MainViewModel, onMessageTo: (String) -> Unit) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    var selected by remember { mutableStateOf<String?>(null) }
    var selectedFt8 by remember { mutableStateOf<String?>(null) }
    var showFt8 by remember { mutableStateOf(true) }
    var centered by remember { mutableStateOf(false) }
    var mapRef by remember { mutableStateOf<MapView?>(null) }

    // Relais, au choix (le bouton passe de l'un à l'autre) :
    //  1 = ceux dont le poste a le canal (le relais est retrouvé dans la
    //      liste par les fréquences et le nom du canal) ;
    //  2 = ceux que le volet Relais propose (son rayon, ses bandes), ou à
    //      50 km du téléphone si ce volet n'a pas encore servi.
    var relaisMode by androidx.compose.runtime.saveable.rememberSaveable {
        androidx.compose.runtime.mutableIntStateOf(0) }
    var selectedRelais by remember { mutableStateOf<Int?>(null) }
    val rel by model.relais.ui.collectAsStateWithLifecycle()
    val fix by PhonePosition.fix.collectAsStateWithLifecycle()
    val proposed by model.proposed.collectAsStateWithLifecycle()
    androidx.compose.runtime.LaunchedEffect(relaisMode) { if (relaisMode != 0) model.relais.load() }
    val relais: List<Pair<fr.f4dvk.rd55sstv.relais.Repeater, fr.f4dvk.rd55sstv.link.MemChannel?>> =
        remember(relaisMode, rel.version, ui.channels.items, proposed,
                 fix?.let { (it.lat * 10).toInt() to (it.lon * 10).toInt() }) {
            val all = model.relais.all
            val R = fr.f4dvk.rd55sstv.relais.Relais
            val mine = ui.channels.items.values.sortedBy { it.pos }
            when (relaisMode) {
                // la position gardée par le poste avec le canal d'abord ; sinon le
                // relais retrouvé dans la liste par les fréquences et le nom
                1 -> mine.mapNotNull { c ->
                    val m = R.match(c, all, fix?.lat, fix?.lon)
                    if (c.hasPlace && !c.isAprs) fr.f4dvk.rd55sstv.relais.Repeater(
                        id = 1_000_000_000 + c.pos, call = c.name.ifEmpty { "canal ${c.pos + 1}" },
                        lat = c.lat!!, lon = c.lon!!, rxHz = c.rxHz, offsetHz = c.txHz - c.rxHz,
                        mode = if (c.am) "AM" else "FM", toneDHz = 0, city = m?.city ?: "",
                        operational = true) to c
                    else m?.let { it to c }
                }.distinctBy { it.first.id }
                2 -> (proposed.ifEmpty {
                        fix?.let { p -> R.near(all, p.lat, p.lon, 50, setOf(0, 1)).map { it.r } } ?: emptyList()
                    }).map { r -> r to mine.firstOrNull { c -> !c.isAprs && c.rxHz == r.rxHz && c.txHz == r.txHz } }
                else -> emptyList()
            }
        }

    Box(Modifier.fillMaxSize()) {
        AndroidView(
            modifier = Modifier.fillMaxSize(),
            factory = { ctx ->
                Configuration.getInstance().userAgentValue = ctx.packageName
                MapView(ctx).apply {
                    setTileSource(TileSourceFactory.MAPNIK)
                    setMultiTouchControls(true)
                    controller.setZoom(9.0)
                    controller.setCenter(GeoPoint(46.5, 2.5))
                    mapRef = this
                }
            },
            update = { map ->
                map.overlays.clear()
                for ((call, s) in ui.stations) {
                    if (!s.hasPos) continue          // sans position : liste seulement
                    val m = Marker(map)
                    m.position = GeoPoint(s.lat, s.lon)
                    val px = (22f * map.resources.displayMetrics.density).toInt().coerceIn(22, 60)  // style aprs.fi
                    val (bmp, anchorV) = markerBitmap(map.context, s.symTable, s.symCode, px, call.trim())
                    m.setAnchor(Marker.ANCHOR_CENTER, anchorV)
                    m.icon = BitmapDrawable(map.resources, bmp)
                    m.title = call
                    m.setOnMarkerClickListener { _, _ -> selected = call; selectedFt8 = null; selectedRelais = null; true }
                    map.overlays.add(m)
                }
                // notre position (celle du téléphone, si sa lecture est en marche)
                fix?.let { p ->
                    val m = Marker(map)
                    m.position = GeoPoint(p.lat, p.lon)
                    val px = (26f * map.resources.displayMetrics.density).toInt()
                    m.setAnchor(Marker.ANCHOR_CENTER, Marker.ANCHOR_CENTER)
                    m.icon = BitmapDrawable(map.resources, meBitmap(px))
                    m.title = "Ma position"
                    m.setOnMarkerClickListener { _, _ -> true }
                    map.overlays.add(0, m)
                }
                // relais : sous tout le reste ; ceux que le poste a déjà en vert
                if (relaisMode != 0) {
                    val px = (26f * map.resources.displayMetrics.density).toInt().coerceIn(26, 80)
                    for ((r, c) in relais) {
                        val m = Marker(map)
                        m.position = GeoPoint(r.lat, r.lon)
                        val (bmp, anchorV) = relaisMarkerBitmap(px, c?.name?.ifEmpty { null } ?: r.call,
                            if (c != null) 0xFF5BD68A.toInt() else 0xFF4FC3F7.toInt())
                        m.setAnchor(Marker.ANCHOR_CENTER, anchorV)
                        m.icon = BitmapDrawable(map.resources, bmp)
                        m.title = r.call
                        m.setOnMarkerClickListener { _, _ ->
                            selectedRelais = r.id; selected = null; selectedFt8 = null; true }
                        map.overlays.add(0, m)
                    }
                }
                // stations FT8 : sous les stations APRS (ajoutées avant elles)
                if (showFt8) {
                    val px = (16f * map.resources.displayMetrics.density).toInt().coerceIn(16, 44)
                    for ((call, f) in ui.spots) {
                        val m = Marker(map)
                        m.position = GeoPoint(f.lat, f.lon)
                        val (bmp, anchorV) = ft8MarkerBitmap(px, "$call ${f.grid}", ft8Color(f.snr))
                        m.setAnchor(Marker.ANCHOR_CENTER, anchorV)
                        m.icon = BitmapDrawable(map.resources, bmp)
                        m.title = call
                        m.setOnMarkerClickListener { _, _ -> selectedFt8 = call; selected = null; selectedRelais = null; true }
                        map.overlays.add(0, m)
                    }
                }
                if (!centered) {
                    val s = ui.stations.values.filter { it.hasPos }.maxByOrNull { it.at }
                    val f = ui.spots.values.maxByOrNull { it.at }
                    val me = fix
                    if (relaisMode != 0 && me != null) {
                        // on regarde les relais : la carte part de chez nous
                        centered = true
                        map.controller.setCenter(GeoPoint(me.lat, me.lon))
                    } else if (s != null) {
                        centered = true
                        map.controller.setCenter(GeoPoint(s.lat, s.lon))
                    } else if (f != null && showFt8) {
                        // le FT8 s'entend loin : vue large
                        centered = true
                        map.controller.setZoom(4.0)
                        map.controller.setCenter(GeoPoint(f.lat, f.lon))
                    }
                }
                map.invalidate()
            },
        )
        DisposableEffect(Unit) {
            onDispose { mapRef?.onDetach() }
        }

        // les relais : masqués → ceux du poste → ceux proposés
        Text(when {
                relaisMode == 0 -> "◇ Relais"
                rel.count == 0 -> "◆ Relais : liste à télécharger (volet Relais)"
                relaisMode == 1 && ui.channels.count < 0 -> "◆ Relais du poste : poste non connecté"
                relaisMode == 1 -> "◆ Relais du poste ${relais.size}"
                proposed.isEmpty() && fix == null -> "◆ Relais proposés : ouvrez le volet Relais"
                else -> "◆ Relais proposés ${relais.size}"
            },
            color = when (relaisMode) { 0 -> Dim; 1 -> Color(0xFF5BD68A); else -> Color(0xFF4FC3F7) },
            fontSize = 13.sp, fontWeight = FontWeight.Bold,
            modifier = Modifier.align(Alignment.TopStart).padding(10.dp)
                .clip(RoundedCornerShape(8.dp)).background(Panel)
                .clickable { relaisMode = (relaisMode + 1) % 3; selectedRelais = null }
                .padding(horizontal = 10.dp, vertical = 6.dp))

        val startPos = rememberPositionStarter(model)
        val posOn by model.posRead.collectAsStateWithLifecycle()
        Text(if (fix != null) "◎ Moi" else if (posOn) "◎ position…" else "◎ Ma position",
            color = if (fix != null) Color(0xFF6EA8FF) else Dim, fontSize = 13.sp, fontWeight = FontWeight.Bold,
            modifier = Modifier.align(Alignment.TopStart).padding(start = 10.dp, top = 52.dp)
                .clip(RoundedCornerShape(8.dp)).background(Panel)
                .clickable {
                    val p = fix
                    if (p != null) mapRef?.controller?.animateTo(GeoPoint(p.lat, p.lon))
                    else if (!posOn) startPos()
                }
                .padding(horizontal = 10.dp, vertical = 6.dp))

        if (ui.stations.isEmpty() && ui.spots.isEmpty() && relaisMode == 0)
            Text(
                "Aucune station pour l'instant : les trames à position entendues " +
                    "par le poste arrivent ici quand la liaison est établie, et les " +
                    "locators FT8 de son écran HF.",
                color = Color.White, fontSize = 13.sp,
                modifier = Modifier.align(Alignment.TopCenter).padding(start = 16.dp, end = 16.dp, top = 98.dp)
                    .clip(RoundedCornerShape(8.dp)).background(Panel).padding(10.dp))

        // les stations FT8 se montrent ou se cachent
        if (ui.spots.isNotEmpty())
            Text(if (showFt8) "◆ FT8 ${ui.spots.size}" else "◇ FT8 masqué",
                color = if (showFt8) Color(0xFFFFB340) else Dim, fontSize = 13.sp,
                fontWeight = FontWeight.Bold,
                modifier = Modifier.align(Alignment.TopEnd).padding(10.dp)
                    .clip(RoundedCornerShape(8.dp)).background(Panel)
                    .clickable { showFt8 = !showFt8; if (!showFt8) selectedFt8 = null }
                    .padding(horizontal = 10.dp, vertical = 6.dp))

        // fiche de la station choisie
        val s = selected?.let { ui.stations[it] }
        if (s != null)
            StationFiche(s, Modifier.align(Alignment.BottomCenter),
                onClose = { selected = null }, onMessage = { onMessageTo(s.src) })
        val f = selectedFt8?.let { ui.spots[it] }
        if (f != null)
            Ft8Fiche(f, Modifier.align(Alignment.BottomCenter), onClose = { selectedFt8 = null })
        relais.firstOrNull { it.first.id == selectedRelais }?.let { (r, c) ->
            Column(Modifier.align(Alignment.BottomCenter).fillMaxWidth().padding(10.dp)
                    .clip(RoundedCornerShape(10.dp)).background(Panel)
                    .clickable { selectedRelais = null }.padding(12.dp)) {
                Text(r.call + (c?.let { "   canal ${it.pos + 1} du poste" } ?: ""), color = Color.White,
                    fontSize = 17.sp, fontWeight = FontWeight.Bold)
                val rx = c?.rxHz ?: r.rxHz; val tx = c?.txHz ?: r.txHz
                val tone = c?.let { ch -> ch.txTone.takeIf { it >= 0 }?.let {
                        fr.f4dvk.rd55sstv.link.MemChannel.CTCSS[it] } ?: 0 } ?: r.toneDHz
                Text("%.4f MHz  %+.1f  %s".format(java.util.Locale.US, rx / 1e6, (tx - rx) / 1e6, r.mode) +
                    (if (tone > 0) "  CTCSS %.1f".format(java.util.Locale.US, tone / 10.0) else ""),
                    color = Color(0xFF4FC3F7), fontSize = 14.sp)
                Text(fr.f4dvk.rd55sstv.relais.Relais.locator(r.lat, r.lon) + "  " + r.city +
                    (fix?.let { p ->
                        val (km, az) = fr.f4dvk.rd55sstv.relais.Relais.distance(p.lat, p.lon, r.lat, r.lon)
                        "" } ?: ""),
                    color = Dim, fontSize = 13.sp)
                // la distance depuis notre position, bien visible
                Text(fix?.let { p ->
                        val (km, az) = fr.f4dvk.rd55sstv.relais.Relais.distance(p.lat, p.lon, r.lat, r.lon)
                        "À %.1f km de vous, azimut %d°".format(km, az)
                    } ?: "Distance : activez « Ma position ».",
                    color = if (fix != null) Color(0xFFFFB340) else Dim, fontSize = 15.sp,
                    fontWeight = FontWeight.Bold)
            }
        }
    }
}

/** Fiche d'une station FT8 : son carré, son dernier message, son SNR. */
@Composable
private fun Ft8Fiche(f: Ft8Spot, modifier: Modifier = Modifier, onClose: () -> Unit) {
    Column(
        modifier.fillMaxWidth().padding(10.dp)
            .clip(RoundedCornerShape(12.dp)).background(Panel).padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp),
    ) {
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text("${f.call}  ·  ${f.grid}", color = Blue, fontWeight = FontWeight.Bold, fontSize = 18.sp)
            Text("✕", color = Dim, fontSize = 16.sp,
                modifier = Modifier.padding(start = 8.dp).clickable { onClose() })
        }
        val fmt = SimpleDateFormat("HH:mm:ss", Locale.FRANCE)
        Text("FT8 · %d dB · %d Hz · %s · %d message(s)".format(f.snr, f.hz, fmt.format(Date(f.at)), f.count),
            color = Color(ft8Color(f.snr)), fontSize = 13.sp)
        Text(f.text, color = Color.White, fontSize = 14.sp,
            fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace)
        Text("Placée au centre du carré ${f.grid} (1° de latitude sur 2° de longitude).",
            color = Dim, fontSize = 12.sp)
    }
}

/** Est-ce une station météo (symbole APRS '_') ? */
private fun Station.isWeather() = symCode == '_'

/**
 * Fiche d'une station : position, heure, chemin, distance/cap, déplacement et
 * — pour une station météo — les relevés décodés. Partagée par la carte et la
 * liste des stations.
 */
@Composable
fun StationFiche(s: Station, modifier: Modifier = Modifier,
                 onClose: () -> Unit, onMessage: () -> Unit) {
    Column(
        modifier.fillMaxWidth().padding(10.dp)
            .clip(RoundedCornerShape(12.dp)).background(Panel).padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(4.dp),
    ) {
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
            Text(s.src, color = Blue, fontWeight = FontWeight.Bold, fontSize = 18.sp)
            Text("✕", color = Dim, fontSize = 16.sp,
                modifier = Modifier.padding(start = 8.dp).clickable { onClose() })
        }
        val fmt = SimpleDateFormat("HH:mm:ss", Locale.FRANCE)
        Text(
            if (s.hasPos)
                "%.5f  %.5f   %s · %d trame(s)".format(s.lat, s.lon, fmt.format(Date(s.at)), s.frames)
            else
                "entendue, sans position   %s · %d trame(s)".format(fmt.format(Date(s.at)), s.frames),
            color = Dim, fontSize = 12.sp)
        Text(if (s.via.isBlank()) "reçue en direct" else "via ${s.via}",
            color = Color(0xFFFFCD5A), fontSize = 13.sp)
        if (s.distM != null && s.brg != null)
            Text("à %.1f km du poste, cap %03d°".format(s.distM / 1000.0, s.brg),
                color = Color(0xFF55E08A), fontSize = 13.sp)
        if (s.course >= 0 || s.alt != null)
            Text(listOfNotNull(
                if (s.course >= 0) "route %03d° à %d km/h".format(s.course, s.speed) else null,
                s.alt?.let { "alt $it m" }).joinToString("  ·  "),
                color = Color(0xFFFFB000), fontSize = 13.sp)
        if (s.text.isNotBlank())
            Text((if (s.isWeather()) "météo : " else "") + s.text,
                color = if (s.isWeather()) Color(0xFF00D2FF) else Color.White, fontSize = 14.sp)
        if (s.telemetry.isNotBlank())
            Text("télémétrie : " + s.telemetry,
                color = Color(0xFFB388FF), fontSize = 13.sp)
        Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
            OutlinedButton(onClick = onClose, modifier = Modifier.weight(1f)) {
                Text("Fermer")
            }
            Button(onClick = onMessage, modifier = Modifier.weight(1f)) {
                Text("Message")
            }
        }
    }
}

/**
 * Onglet Stations : la liste de toutes les stations entendues, la plus récente
 * en tête, avec leur vrai symbole APRS. Un appui ouvre la fiche (position,
 * chemin, météo si station météo) et permet d'envoyer un message.
 */
@Composable
fun StationsScreen(model: MainViewModel, onMessageTo: (String) -> Unit) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    var selected by remember { mutableStateOf<String?>(null) }
    val ctx = androidx.compose.ui.platform.LocalContext.current

    val stations = remember(ui.stations) {
        ui.stations.values.sortedByDescending { it.at }
    }

    Box(Modifier.fillMaxSize()) {
        if (stations.isEmpty())
            Text(
                "Aucune station pour l'instant : les trames à position entendues " +
                    "par le poste arrivent ici quand la liaison est établie.",
                color = Color.White, fontSize = 13.sp,
                modifier = Modifier.align(Alignment.TopCenter).padding(16.dp)
                    .clip(RoundedCornerShape(8.dp)).background(Panel).padding(10.dp))
        else
            LazyColumn(Modifier.fillMaxSize().padding(8.dp),
                verticalArrangement = Arrangement.spacedBy(6.dp)) {
                items(stations, key = { it.src }) { s ->
                    StationRow(ctx, s) { selected = s.src }
                }
            }

        val sel = selected?.let { ui.stations[it] }
        if (sel != null)
            StationFiche(sel, Modifier.align(Alignment.BottomCenter),
                onClose = { selected = null }, onMessage = { onMessageTo(sel.src) })
    }
}

/**
 * Onglet Trafic : chaque trame APRS entendue (station, télémétrie, météo,
 * statut, message), dans l'ordre chronologique, la plus récente en haut.
 */
@Composable
fun TrafficScreen(model: MainViewModel) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    Box(Modifier.fillMaxSize()) {
        if (ui.traffic.isEmpty())
            Text("Rien entendu pour l'instant : le trafic APRS reçu par le poste s'affiche ici.",
                color = Color.White, fontSize = 13.sp,
                modifier = Modifier.align(Alignment.TopCenter).padding(16.dp)
                    .clip(RoundedCornerShape(8.dp)).background(Panel).padding(10.dp))
        else
            LazyColumn(Modifier.fillMaxSize().padding(horizontal = 8.dp, vertical = 6.dp)) {
                items(ui.traffic) { line ->
                    val time = line.take(8)                       // "HH:mm:ss"
                    val rest = if (line.length > 8) line.substring(8) else ""
                    val isMsg = rest.contains(">")
                    val styled = buildAnnotatedString {
                        withStyle(SpanStyle(color = Color(0xFFFFB000))) { append(time) }  // heure en ambre
                        withStyle(SpanStyle(
                            color = if (isMsg) Color(0xFF2F7BFF) else Color(0xFFCCD3DD))
                        ) { append(rest) }
                    }
                    Text(styled,
                        fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
                        fontSize = 11.sp, maxLines = 2,
                        modifier = Modifier.fillMaxWidth().padding(vertical = 1.dp))
                }
            }
    }
}

/**
 * Onglet Journal : le trafic Bluetooth en clair (trames reçues, ACK envoyés,
 * connexions), le plus récent en haut. Pour diagnostiquer la réception.
 */
@Composable
fun LogScreen(model: MainViewModel) {
    val ui by model.messages.state.collectAsStateWithLifecycle()
    Box(Modifier.fillMaxSize()) {
        if (ui.log.isEmpty())
            Text("Journal vide : connecte le poste pour voir le trafic.",
                color = Color.White, fontSize = 13.sp,
                modifier = Modifier.align(Alignment.TopCenter).padding(16.dp)
                    .clip(RoundedCornerShape(8.dp)).background(Panel).padding(10.dp))
        else
            LazyColumn(Modifier.fillMaxSize().padding(horizontal = 8.dp, vertical = 6.dp)) {
                items(ui.log) { line ->
                    Text(line,
                        color = when {
                            line.contains("coupée") || line.contains("refus") -> Color(0xFFE57373)
                            line.contains("→ ACK") -> Color(0xFF7F8FA6)
                            line.contains("STATION") -> Color(0xFF55E08A)
                            line.contains("MSG") -> Color(0xFF2F7BFF)
                            else -> Color(0xFFCCD3DD)
                        },
                        fontFamily = androidx.compose.ui.text.font.FontFamily.Monospace,
                        fontSize = 11.sp, maxLines = 1,
                        modifier = Modifier.fillMaxWidth().padding(vertical = 1.dp))
                }
            }
    }
}

/** Une ligne de la liste : symbole APRS, indicatif, distance et météo brève. */
@Composable
private fun StationRow(ctx: Context, s: Station, onClick: () -> Unit) {
    val px = (28f * ctx.resources.displayMetrics.density).toInt().coerceIn(28, 80)
    val bmp = remember(s.symTable, s.symCode) {
        AprsSymbols.icon(ctx, s.symTable, s.symCode, px).asImageBitmap()
    }
    Row(
        Modifier.fillMaxWidth().clip(RoundedCornerShape(10.dp)).background(Panel)
            .clickable { onClick() }.padding(10.dp),
        verticalAlignment = Alignment.CenterVertically,
        horizontalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        androidx.compose.foundation.Image(bmp, contentDescription = null,
            modifier = Modifier.size(32.dp))
        Column(Modifier.weight(1f)) {
            Text(s.src, color = Blue, fontWeight = FontWeight.Bold, fontSize = 16.sp)
            val sub = buildList {
                if (s.distM != null) add("%.1f km".format(s.distM / 1000.0))
                else if (!s.hasPos) add("sans position")
                if (s.text.isNotBlank()) add(s.text)
            }.joinToString("  ·  ")
            if (sub.isNotBlank())
                Text(sub, color = if (s.isWeather()) Color(0xFF00D2FF) else Dim,
                    fontSize = 12.sp, maxLines = 1)
        }
        val fmt = SimpleDateFormat("HH:mm", Locale.FRANCE)
        Text(fmt.format(Date(s.at)), color = Dim, fontSize = 11.sp)
    }
}

