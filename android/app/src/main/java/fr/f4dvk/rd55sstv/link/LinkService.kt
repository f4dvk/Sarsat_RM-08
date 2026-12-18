package fr.f4dvk.rd55sstv.link

import android.app.Application
import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.os.Build
import android.os.IBinder
import fr.f4dvk.rd55sstv.R
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.flow.collectLatest
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.launch

/**
 * La liaison Bluetooth du poste, partagée par l'interface et le service :
 * elle vit au niveau de l'application, pas d'un écran.
 */
object Link {
    lateinit var session: MessagesSession
        private set

    fun init(app: Application) {
        if (!::session.isInitialized)
            session = MessagesSession(app, CoroutineScope(SupervisorJob() + Dispatchers.Default))
    }
}

/**
 * Service de premier plan : tant que la liaison est demandée, il tient le
 * processus en vie (Android coupe les applications en arrière-plan, et la
 * liaison avec le poste doit survivre à l'écran éteint). Sa notification
 * permanente montre l'état ; celle des messages reçus est à part.
 */
class LinkService : Service() {
    private var watch: Job? = null
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Main)

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        Link.init(application)
        val nm = getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager
        nm.createNotificationChannel(
            NotificationChannel("liaison", "Liaison avec le poste",
                NotificationManager.IMPORTANCE_LOW).apply {
                description = "Liaison Bluetooth permanente avec le poste (RD-55 ou RM-08)"
            })
        // écran éteint, la position du téléphone ne continue d'être lue que si
        // le service en a le type, qu'Android refuse sans l'autorisation
        if (Build.VERSION.SDK_INT >= 29) {
            var type = android.content.pm.ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE
            if (fr.f4dvk.rd55sstv.PhonePosition.allowed(this) && fr.f4dvk.rd55sstv.PhonePosition.on.value)
                type = type or android.content.pm.ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION
            runCatching { startForeground(1, note("liaison avec le poste…"), type) }
                .onFailure {
                    startForeground(1, note("liaison avec le poste…"),
                        android.content.pm.ServiceInfo.FOREGROUND_SERVICE_TYPE_CONNECTED_DEVICE)
                }
        } else startForeground(1, note("liaison avec le poste…"))

        // la notification suit l'état de la liaison (pas chaque POLL : seul
        // un texte différent la refait)
        watch?.cancel()
        watch = scope.launch {
            Link.session.state.map { s ->
                when (s.link) {
                    LinkState.Connected -> if (s.status.at != 0L) "connecté au ${s.status.modelName}"
                                           else "connecté au poste"
                    LinkState.Searching -> "recherche du poste…"
                    is LinkState.Lost -> "liaison perdue, nouvel essai…"
                    LinkState.Off -> "liaison coupée"
                }
            }.distinctUntilChanged().collectLatest { text ->
                runCatching { nm.notify(1, note(text)) }
            }
        }
        return START_STICKY
    }

    override fun onDestroy() {
        watch?.cancel()
        super.onDestroy()
    }

    private fun note(text: String): Notification {
        val open = PendingIntent.getActivity(this, 0,
            packageManager.getLaunchIntentForPackage(packageName),
            PendingIntent.FLAG_IMMUTABLE)
        return Notification.Builder(this, "liaison")
            .setSmallIcon(android.R.drawable.stat_sys_data_bluetooth)
            .setContentTitle(getString(R.string.app_name))
            .setContentText(text)
            .setContentIntent(open)
            .setOngoing(true)
            .build()
    }

    companion object {
        fun start(context: Context) {
            val i = Intent(context, LinkService::class.java)
            if (Build.VERSION.SDK_INT >= 26) context.startForegroundService(i)
            else context.startService(i)
        }

        fun stop(context: Context) {
            context.stopService(Intent(context, LinkService::class.java))
        }
    }
}
