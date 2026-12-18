package fr.f4dvk.rd55sstv

import android.content.ContentResolver
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Canvas
import android.graphics.Matrix
import android.graphics.Paint
import android.graphics.RectF
import android.net.Uri
import androidx.exifinterface.media.ExifInterface
import java.io.ByteArrayOutputStream

/** Les deux tailles d'image que le poste sait emettre. */
enum class Definition(val width: Int, val height: Int, val label: String) {
    FULL(640, 496, "640 × 496 (PD120 en pleine définition)"),
    HALF(320, 256, "320 × 256 (transfert plus court)"),
}

object Picture {
    /** Charge la photo, reduite a ce qui sert (2000 points au plus), et redressee. */
    fun load(resolver: ContentResolver, uri: Uri): Bitmap? {
        val bounds = BitmapFactory.Options().apply { inJustDecodeBounds = true }
        // en mesure seule, decodeStream ne rend rien : seules les dimensions comptent
        (resolver.openInputStream(uri) ?: return null).use { BitmapFactory.decodeStream(it, null, bounds) }
        if (bounds.outWidth <= 0) return null
        var sample = 1
        while (maxOf(bounds.outWidth, bounds.outHeight) / (sample * 2) >= 2000) sample *= 2
        val opts = BitmapFactory.Options().apply { inSampleSize = sample }
        val raw = resolver.openInputStream(uri)?.use { BitmapFactory.decodeStream(it, null, opts) } ?: return null

        val turn = runCatching {
            resolver.openInputStream(uri)?.use {
                when (ExifInterface(it).getAttributeInt(ExifInterface.TAG_ORIENTATION, ExifInterface.ORIENTATION_NORMAL)) {
                    ExifInterface.ORIENTATION_ROTATE_90 -> 90f
                    ExifInterface.ORIENTATION_ROTATE_180 -> 180f
                    ExifInterface.ORIENTATION_ROTATE_270 -> 270f
                    else -> 0f
                }
            }
        }.getOrNull() ?: 0f
        if (turn == 0f) return raw
        return Bitmap.createBitmap(raw, 0, 0, raw.width, raw.height, Matrix().apply { postRotate(turn) }, true)
    }

    /**
     * La partie de la photo qui sera envoyee, en fractions de la photo
     * (gauche, haut, droite, bas) : un cadre aux proportions de l'image du
     * poste, agrandi de [zoom] (1 = le plus grand cadre possible) et deplace
     * de [panX], [panY] (de -1 a 1, 0 = centre).
     */
    fun cropRect(srcW: Int, srcH: Int, def: Definition, zoom: Float, panX: Float, panY: Float): RectF {
        val want = def.width.toFloat() / def.height
        val have = srcW.toFloat() / srcH
        var w = if (have > want) want / have else 1f        // fraction de la largeur
        var h = if (have > want) 1f else have / want
        val z = zoom.coerceAtLeast(1f)
        w /= z; h /= z
        val cx = 0.5f + panX.coerceIn(-1f, 1f) * (1f - w) / 2f
        val cy = 0.5f + panY.coerceIn(-1f, 1f) * (1f - h) / 2f
        return RectF(cx - w / 2f, cy - h / 2f, cx + w / 2f, cy + h / 2f)
    }

    /** L'image a la taille du poste. */
    fun render(src: Bitmap, def: Definition, zoom: Float, panX: Float, panY: Float): Bitmap {
        val r = cropRect(src.width, src.height, def, zoom, panX, panY)
        val out = Bitmap.createBitmap(def.width, def.height, Bitmap.Config.ARGB_8888)
        val from = android.graphics.Rect(
            (r.left * src.width).toInt(), (r.top * src.height).toInt(),
            (r.right * src.width).toInt().coerceAtMost(src.width), (r.bottom * src.height).toInt().coerceAtMost(src.height))
        Canvas(out).drawBitmap(src, from, RectF(0f, 0f, def.width.toFloat(), def.height.toFloat()),
            Paint(Paint.FILTER_BITMAP_FLAG or Paint.ANTI_ALIAS_FLAG))
        return out
    }

    /** Pour l'UV-5R Mini : le carré central, en 128 x 128 RGB565, octet bas d'abord. */
    fun rgb565(image: Bitmap): ByteArray {
        val side = minOf(image.width, image.height)
        val out = Bitmap.createBitmap(128, 128, Bitmap.Config.ARGB_8888)
        val x0 = (image.width - side) / 2
        val y0 = (image.height - side) / 2
        Canvas(out).drawBitmap(image, android.graphics.Rect(x0, y0, x0 + side, y0 + side), RectF(0f, 0f, 128f, 128f),
            Paint(Paint.FILTER_BITMAP_FLAG or Paint.ANTI_ALIAS_FLAG))
        val px = IntArray(128 * 128)
        out.getPixels(px, 0, 128, 0, 0, 128, 128)
        val b = ByteArray(2 * px.size)
        for (i in px.indices) {
            val c = px[i]
            val v = ((c shr 19 and 0x1F) shl 11) or ((c shr 10 and 0x3F) shl 5) or (c shr 3 and 0x1F)
            b[2 * i] = v.toByte()
            b[2 * i + 1] = (v shr 8).toByte()
        }
        return b
    }

    /** JPEG de base (non progressif), le seul que le poste decode. */
    fun jpeg(image: Bitmap, quality: Int): ByteArray {
        val out = ByteArrayOutputStream()
        image.compress(Bitmap.CompressFormat.JPEG, quality.coerceIn(10, 95), out)
        return out.toByteArray()
    }
}
