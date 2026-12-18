plugins {
    id("com.android.application") version "9.5.1" apply false
    // AGP 9 compile le Kotlin lui-meme ; declarer ici le plugin Kotlin
    // (sans l'appliquer) fixe juste sa version, qui doit etre identique a
    // celle du plugin du compilateur Compose.
    id("org.jetbrains.kotlin.android") version "2.4.21" apply false
    id("org.jetbrains.kotlin.plugin.compose") version "2.4.21" apply false
}
