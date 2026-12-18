package fr.f4dvk.rd55sstv

import android.graphics.Bitmap
import android.net.Uri
import androidx.exifinterface.media.ExifInterface
import androidx.test.ext.junit.runners.AndroidJUnit4
import androidx.test.platform.app.InstrumentationRegistry
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Test
import org.junit.runner.RunWith
import java.io.File

/** Ouverture d'une photo comme le fait l'application : grande, puis tournee. */
@RunWith(AndroidJUnit4::class)
class LoadTest {
    private fun photo(w: Int, h: Int, orientation: Int?): Uri {
        val ctx = InstrumentationRegistry.getInstrumentation().targetContext
        val f = File(ctx.cacheDir, "load_$w.jpg")
        f.outputStream().use { Bitmap.createBitmap(w, h, Bitmap.Config.ARGB_8888).compress(Bitmap.CompressFormat.JPEG, 80, it) }
        if (orientation != null)
            ExifInterface(f.path).apply { setAttribute(ExifInterface.TAG_ORIENTATION, orientation.toString()); saveAttributes() }
        return Uri.fromFile(f)
    }

    @Test fun grandePhotoReduite() {
        val ctx = InstrumentationRegistry.getInstrumentation().targetContext
        val b = Picture.load(ctx.contentResolver, photo(4000, 3000, null))
        assertNotNull(b); assertEquals(2000, b!!.width); assertEquals(1500, b.height)
    }

    @Test fun photoTournee() {
        val ctx = InstrumentationRegistry.getInstrumentation().targetContext
        val b = Picture.load(ctx.contentResolver, photo(800, 600, ExifInterface.ORIENTATION_ROTATE_90))
        assertNotNull(b); assertEquals(600, b!!.width); assertEquals(800, b.height)
    }
}
