package fr.f4dvk.rd55sstv

import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import org.junit.Assert.assertTrue
import org.junit.Test
import org.junit.runner.RunWith
import java.io.File

/**
 * Ecrit les JPEG que l'application produirait, a plusieurs qualites, dans les
 * fichiers de l'application : ils sont ensuite repris sur le PC et passes au
 * decodeur du poste (tests/jpgd), qui ne connait que le JPEG de base.
 *   adb pull /sdcard/Android/data/fr.f4dvk.rd55sstv/files/jpeg
 */
@RunWith(AndroidJUnit4::class)
class JpegTest {
    @Test fun writeSamples() {
        val ctx = InstrumentationRegistry.getInstrumentation().targetContext
        val dir = File(ctx.getExternalFilesDir(null), "jpeg").apply { mkdirs() }
        // une image avec des aplats, des degrades et du detail
        val src = Bitmap.createBitmap(1600, 1200, Bitmap.Config.ARGB_8888)
        val c = Canvas(src)
        val p = Paint(Paint.ANTI_ALIAS_FLAG)
        for (y in 0 until 1200 step 4) {
            p.color = Color.rgb(y * 255 / 1200, 255 - y * 255 / 1200, (y * 7) % 256)
            c.drawRect(0f, y.toFloat(), 1600f, y + 4f, p)
        }
        p.color = Color.WHITE; c.drawCircle(800f, 600f, 300f, p)
        p.color = Color.BLACK; p.textSize = 120f; c.drawText("RD-55 SSTV", 480f, 640f, p)
        for (i in 0 until 400) { p.color = Color.rgb(i * 37 % 256, i * 91 % 256, i * 53 % 256); c.drawPoint((i * 131 % 1600).toFloat(), (i * 71 % 1200).toFloat(), p) }

        for (def in Definition.entries) for (q in intArrayOf(30, 60, 90)) {
            val img = Picture.render(src, def, 1.5f, 0.3f, -0.2f)
            val data = Picture.jpeg(img, q)
            assertTrue(data.size in 500..126960)
            File(dir, "${def.width}x${def.height}_q$q.jpg").writeBytes(data)
        }
    }
}
