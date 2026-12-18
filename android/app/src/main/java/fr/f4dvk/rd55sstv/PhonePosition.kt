package fr.f4dvk.rd55sstv

import android.Manifest
import android.annotation.SuppressLint
import android.content.Context
import android.content.pm.PackageManager
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.os.Looper
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow

/** Une position lue par le téléphone. */
data class Fix(
    val lat: Double,
    val lon: Double,
    val altM: Int?,            // null : inconnue
    val speedKmh: Double?,
    val course: Int?,          // degrés, null à l'arrêt ou inconnu
    val accuracyM: Int,
    val gps: Boolean,          // satellites (sinon réseau : moins précise)
    val at: Long,              // ms, horloge du téléphone
)

/**
 * La position du téléphone (GPS et réseau), sans les services Google : elle
 * centre la recherche des relais et peut être donnée au poste connecté, pour
 * ceux qui n'ont pas de GPS.
 */
object PhonePosition {
    private val _fix = MutableStateFlow<Fix?>(null)
    val fix: StateFlow<Fix?> = _fix

    private val _on = MutableStateFlow(false)
    /** La lecture tourne. */
    val on: StateFlow<Boolean> = _on

    private var lm: LocationManager? = null

    private val listener = object : LocationListener {
        override fun onLocationChanged(l: Location) = take(l)
        override fun onProviderEnabled(provider: String) {}
        override fun onProviderDisabled(provider: String) {}
        @Deprecated("Deprecated in Java")
        override fun onStatusChanged(provider: String?, status: Int, extras: android.os.Bundle?) {}
    }

    fun allowed(context: Context): Boolean =
        context.checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED ||
        context.checkSelfPermission(Manifest.permission.ACCESS_COARSE_LOCATION) == PackageManager.PERMISSION_GRANTED

    /** La position du téléphone est coupée dans ses réglages. */
    fun disabled(context: Context): Boolean {
        val m = context.getSystemService(Context.LOCATION_SERVICE) as LocationManager
        return !androidx.core.location.LocationManagerCompat.isLocationEnabled(m)
    }

    private fun take(l: Location) {
        val gps = l.provider == LocationManager.GPS_PROVIDER
        val old = _fix.value
        // une position du réseau ne remplace pas une position GPS récente
        if (!gps && old != null && old.gps && l.time - old.at < 30_000) return
        _fix.value = Fix(
            lat = l.latitude, lon = l.longitude,
            altM = if (l.hasAltitude()) l.altitude.toInt() else null,
            speedKmh = if (l.hasSpeed()) l.speed * 3.6 else null,
            course = if (l.hasBearing() && l.hasSpeed() && l.speed > 0.5f) l.bearing.toInt() else null,
            accuracyM = if (l.hasAccuracy()) l.accuracy.toInt() else 9999,
            gps = gps, at = l.time)
    }

    /** Lance la lecture ; sans autorisation, ne fait rien et rend false. */
    @SuppressLint("MissingPermission")
    fun start(context: Context): Boolean {
        if (!allowed(context)) return false
        if (_on.value) return true
        val m = context.applicationContext.getSystemService(Context.LOCATION_SERVICE) as LocationManager
        lm = m
        val fine = context.checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) ==
            PackageManager.PERMISSION_GRANTED
        var any = false
        for (p in listOf(LocationManager.GPS_PROVIDER, LocationManager.NETWORK_PROVIDER)) {
            if (p == LocationManager.GPS_PROVIDER && !fine) continue
            runCatching {
                if (m.allProviders.contains(p)) {
                    // tout de suite : la dernière position connue, si elle est récente
                    m.getLastKnownLocation(p)?.let {
                        if (System.currentTimeMillis() - it.time < 10 * 60_000L) take(it)
                    }
                    m.requestLocationUpdates(p, 5_000L, 5f, listener, Looper.getMainLooper())
                    any = true
                }
            }
        }
        _on.value = any
        return any
    }

    fun stop() {
        runCatching { lm?.removeUpdates(listener) }
        _on.value = false
    }
}
