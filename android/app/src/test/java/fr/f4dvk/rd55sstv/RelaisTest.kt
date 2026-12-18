package fr.f4dvk.rd55sstv

import fr.f4dvk.rd55sstv.link.MemChannel
import fr.f4dvk.rd55sstv.link.Proto
import fr.f4dvk.rd55sstv.link.RadioChoice
import fr.f4dvk.rd55sstv.relais.ChannelStyle
import fr.f4dvk.rd55sstv.relais.Relais
import fr.f4dvk.rd55sstv.relais.Repeater
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.StringReader

class RelaisTest {
    // deux entrées telles que hearham.com les donne, plus une sans fréquence
    private val json = """[{"id":1,"callsign":"f1zsy","latitude":48.86,"longitude":2.27,"city":"Paris 16, France",
        "group":"","internet_node":"","mode":"FM","encode":"88.5","decode":"88.5","frequency":145700000,
        "offset":-600000,"description":"accolade } et \"guillemets\" dans le texte\nligne","power":"unknown",
        "operational":1,"restriction":""},
        {"id":2,"callsign":"F1ZEI","latitude":48.88,"longitude":2.42,"city":"Les Lilas","mode":"DMR   ",
        "encode":"CC1","decode":"","frequency":430175000,"offset":9400000,"description":"","operational":1},
        {"id":3,"callsign":"X","latitude":0,"longitude":0,"frequency":0,"offset":0}]"""

    private fun all(): List<Repeater> = ArrayList<Repeater>().also { l -> Relais.parse(StringReader(json)) { l.add(it) } }

    @Test fun parses() {
        val l = all()
        assertEquals(2, l.size)
        assertEquals("F1ZSY", l[0].call)
        assertEquals(145_700_000L, l[0].rxHz)
        assertEquals(145_100_000L, l[0].txHz)
        assertEquals(885, l[0].toneDHz)
        assertTrue(l[0].fm)
        assertEquals("DMR", l[1].mode)
        assertEquals(0, l[1].toneDHz)
        assertFalse(l[1].fm)
        assertEquals(1, l[1].band)
    }

    @Test fun keptFileRoundTrip() {
        for (r in all()) assertEquals(r, Relais.fromLine(Relais.line(r)))
    }

    @Test fun nearAndFilters() {
        val l = all()
        // le relais seulement DMR n'est jamais proposé : le poste ne sait pas le faire
        val n = Relais.near(l, 48.85, 2.35, 50, setOf(0, 1))
        assertEquals(listOf("F1ZSY"), n.map { it.r.call })
        assertTrue(n[0].km < 10)
        assertTrue(Relais.near(l, 48.85, 2.35, 50, setOf(1)).isEmpty())
        assertTrue(Relais.near(l, 43.6, 1.44, 100, setOf(0, 1)).isEmpty())
    }

    @Test fun usable() {
        val r = all()[0]
        assertTrue(r.usable)
        assertFalse(r.copy(mode = "DMR").usable)
        assertFalse(r.copy(rxHz = 1_297_000_000L).usable)                      // 23 cm
        assertFalse(r.copy(rxHz = 145_700_000L, offsetHz = -116_000_000L).usable) // entrée hors bande
        assertTrue(r.copy(rxHz = 145_475_000L, offsetHz = 287_125_000L).usable)   // transpondeur 2 m / 70 cm
    }

    @Test fun channelToRepeater() {
        val a = all()[0]
        val b = a.copy(id = 99, call = "F9ZZZ", lat = 43.6, lon = 1.44)        // mêmes fréquences, à Toulouse
        val l = listOf(a, b)
        val c = Relais.channel(a)
        assertEquals(a, Relais.match(c, l, null, null))                        // par le nom
        assertEquals(b, Relais.match(c.copy(name = "TLS"), l, 43.5, 1.5))      // le plus proche
        assertNull(Relais.match(c.copy(name = "TLS"), l, null, null))          // ambigu sans position
        assertEquals(a, Relais.match(c.copy(rxHz = 145_712_500L, txHz = 145_112_500L), l, null, null)) // corrigé
        assertNull(Relais.match(c.copy(rxHz = 433_500_000L, txHz = 433_500_000L, name = "PMR"), l, 48.0, 2.0))
    }

    @Test fun distance() {
        val (km, az) = Relais.distance(48.8566, 2.3522, 43.6045, 1.4440)   // Paris → Toulouse
        assertEquals(588.0, km, 3.0)
        assertTrue(az in 185..190)
    }

    @Test fun channel() {
        val c = Relais.channel(all()[0], ChannelStyle(2500, false))
        assertEquals(MemChannel.NEW, c.pos)
        assertEquals(145_700_000L, c.rxHz)
        assertEquals(145_100_000L, c.txHz)
        assertEquals(885, MemChannel.CTCSS[c.txTone])
        assertEquals(-1, c.rxTone)
        assertEquals("F1ZSY", c.name)
        assertEquals(2500, c.powerMw)
        assertFalse(c.wide)
        // relu tel que le poste le rendrait : la position de la station revient avec
        val back = MemChannel.parse(7, c.wire(), 0)
        assertEquals(42, c.wire().size)
        assertEquals(48.86, back.lat!!, 1e-6); assertEquals(2.27, back.lon!!, 1e-6)
        // un firmware d'avant le locator ne rend que 34 octets : pas de position
        val old = MemChannel.parse(7, c.wire().copyOf(34), 0)
        assertNull(old.lat); assertEquals(c.rxHz, old.rxHz); assertEquals("F1ZSY", old.name)
        assertNull(MemChannel.parse(7, c.copy(lat = null, lon = null).wire(), 0).lat)
        val south = MemChannel.parse(1, c.copy(lat = -0.5, lon = -179.25).wire(), 0)
        assertEquals(-0.5, south.lat!!, 1e-6); assertEquals(-179.25, south.lon!!, 1e-6)
        assertTrue(Relais.known(all()[0], listOf(back)))
        assertFalse(Relais.known(all()[1], listOf(back)))
    }

    @Test fun tones() {
        assertEquals(-1, Relais.toneIndex(0))
        assertEquals(1000, MemChannel.CTCSS[Relais.toneIndex(1000)])
        assertEquals(-1, Relais.toneIndex(1750))
        assertEquals(770, Relais.tone("77"))
        assertEquals(0, Relais.tone("0.00"))
    }

    @Test fun locator() {
        assertEquals("JN18EU", Relais.locator(48.8566, 2.3522))
        val (lat, lon) = Relais.fromLocator("jn18eu")!!
        assertEquals(48.85, lat, 0.03)
        assertEquals(2.37, lon, 0.05)
        assertNull(Relais.fromLocator("JN1"))
        assertNull(Relais.fromLocator("ZZ18"))
    }

    @Test fun positionFrame() {
        val p = Proto.position(48.8566, -2.5, 35, 12.34, 271, 8)
        assertEquals(16, p.size)
        fun i32(a: Int) = (p[a].toInt() and 0xFF) or ((p[a + 1].toInt() and 0xFF) shl 8) or
            ((p[a + 2].toInt() and 0xFF) shl 16) or (p[a + 3].toInt() shl 24)
        fun u16(a: Int) = (p[a].toInt() and 0xFF) or ((p[a + 1].toInt() and 0xFF) shl 8)
        assertEquals(48_856_600, i32(0))
        assertEquals(-2_500_000, i32(4))
        assertEquals(35, u16(8)); assertEquals(123, u16(10)); assertEquals(271, u16(12)); assertEquals(8, u16(14))
        val q = Proto.position(0.0, 0.0, null, null, null, 9)
        assertEquals(0x7FFF, (q[8].toInt() and 0xFF) or ((q[9].toInt() and 0xFF) shl 8))
        assertEquals(0xFFFF, (q[12].toInt() and 0xFF) or ((q[13].toInt() and 0xFF) shl 8))
    }

    // deux lignes de la page du REF telles qu'elle les donne, une balise et un relais arrêté
    private fun refRow(call: String, kind: String, state: String, tx: String, rx: String, type: String,
                       mode: String, multi: String, ctcss: String) = """<tr>
        <td class = "droite rose"></td>
        <td class = "rose"><a href = "http://stations.r-e-f.org/station.php?lat=48.856600000000&lon=2.3522000000000&mon_loc=JN03TJ00AA&indicatif=$call" target = "blank">$call</a></td>
        <td class = "rose">$kind</td><td class = "rose">PARIS</td><td class = "centre rose">F1ABC</td>
        <td class = "centre violet">$state</td><td class = "vert">JN18EU00AA</td>
        <td class = "droite vert">220&nbsp;m</td><td class = "droite vert">116&nbsp;km</td><td class = "droite vert">45&nbsp;°</td>
        <td class = "droite jaune">70 cm</td><td class = "droite jaune">$tx</td><td class = "droite jaune">$rx</td>
        <td class = "droite jaune">1,600&nbsp;MHz</td><td class = "droite jaune">$type</td><td class = "jaune"></td>
        <td class = "centre jaune">$mode</td><td class = "centre jaune">$multi</td><td class = "centre jaune">$ctcss</td>
        <td class = "droite bleu"></td><td class = "bleu"></td><td class = "centre bleu">V</td>
        <td class = "droite bleu"></td><td class = "droite bleu"></td><td class = "orange"></td><td></td></tr>"""

    @Test fun refList() {
        val l = Relais.parseRef("<table><tr><th>indicatif</th></tr>" +
            refRow("F1ZRE", "relais", "Actif", "430,2500&nbsp;MHz", "431,8500&nbsp;MHz", "analogique", "FM", "", "67,0&nbsp;Hz") +
            refRow("F1ZXX", "relais", "Arret", "1&nbsp;297,0000&nbsp;MHz", "1&nbsp;291,0000&nbsp;MHz", "numérique", "C4FM", "Multimode", "") +
            refRow("F1ZYY", "relais", "Actif", "145,6750&nbsp;MHz", "145,0750&nbsp;MHz", "analogique", "FM", "", "1&nbsp;750,0&nbsp;Hz") +
            refRow("F1ZRE", "relais", "Actif", "430,2500&nbsp;MHz", "431,8500&nbsp;MHz", "numérique", "DMR", "Multimode", "") +
            refRow("F5ZZZ", "balise", "Actif", "144,4500&nbsp;MHz", "", "", "Balise", "", "") +
            refRow("F1ZAP", "relais", "Actif", "144,8000&nbsp;MHz", "144,8000&nbsp;MHz", "numérique", "APRS", "", "") +
            "</table>")
        assertEquals(listOf("F1ZRE", "F1ZXX", "F1ZYY"), l.map { it.call })
        val r = l[0]
        assertEquals(430_250_000L, r.rxHz); assertEquals(431_850_000L, r.txHz)
        assertEquals(670, r.toneDHz); assertEquals("DMR/FM", r.mode); assertTrue(r.operational)
        assertEquals("JN18EU", Relais.locator(r.lat, r.lon))
        assertEquals(48.857, r.lat, 0.001); assertEquals(2.352, r.lon, 0.001)
        assertEquals("PARIS", r.city); assertTrue(r.id < 0)
        assertEquals(1_297_000_000L, l[1].rxHz); assertEquals("YSF/FM", l[1].mode); assertFalse(l[1].operational)
        assertEquals(0, l[2].toneDHz); assertEquals("PARIS (1750 Hz)", l[2].city)
        assertEquals(r, Relais.fromLine(Relais.line(r)))
    }

    @Test fun aviation() {
        val freqs = sequenceOf(
            "\"id\",\"airport_ref\",\"airport_ident\",\"type\",\"description\",\"frequency_mhz\"",
            "52443,4185,\"LFPG\",\"TWR\",\"DE GAULLE TWR\",119.25",
            "52438,4185,\"LFPG\",\"ATIS\",\"DE GAULLE ATIS\",127.125",
            "60000,4185,\"LFPG\",\"ILS\",\"LOC 09L\",110.1",              // radionavigation : écartée
            "70518,6528,\"00CA\",\"CTAF\",\"CTAF\",122.9")                // aérodrome absent du second fichier
        val ports = sequenceOf(
            "\"id\",\"ident\",\"type\",\"name\",\"latitude_deg\",\"longitude_deg\",\"elevation_ft\"",
            "4185,\"LFPG\",\"large_airport\",\"Charles de Gaulle, \"\"Roissy\"\"\",49.012798,2.55,392")
        val l = Relais.parseAviation(freqs, ports)
        assertEquals(listOf("LFPG TWR", "LFPG ATIS"), l.map { it.call })
        val r = l[0]
        assertEquals(119_250_000L, r.rxHz); assertEquals(0L, r.offsetHz); assertTrue(r.air); assertTrue(r.usable)
        assertEquals("DE GAULLE TWR · Charles de Gaulle, \"Roissy\"", r.city)
        assertEquals(49.0128, r.lat, 0.0001)
        assertTrue(l[0].id != l[1].id); assertTrue(r.id < -0x40000000)
        assertEquals(r, Relais.fromLine(Relais.line(r)))
        // le canal : AM, écoute seule, sans tonalité
        val c = Relais.channel(r)
        assertTrue(c.am); assertTrue(c.rxOnly); assertTrue(c.wide)
        assertEquals(c.rxHz, c.txHz); assertEquals(-1, c.txTone); assertEquals("LFPG TWR", c.name)
        // proposé dans la bande aviation seulement, jamais parmi les relais
        assertEquals(2, Relais.near(l, 48.85, 2.35, 50, setOf(2)).size)
        assertTrue(Relais.near(l, 48.85, 2.35, 50, setOf(0, 1)).isEmpty())
        assertEquals(listOf("a", "b,c", "d\"e", ""), Relais.csv("a,\"b,c\",\"d\"\"e\","))
    }

    @Test fun radioFromAdvertisement() {
        assertEquals(RadioChoice.RD55, RadioChoice.of("WX_UART2BLE", ""))
        assertEquals(RadioChoice.RD55, RadioChoice.of(null, "\u0002\u0001\u0006WX_UART2BLE"))
        assertEquals(RadioChoice.RM08, RadioChoice.of("walkie-talkie", ""))
        assertEquals(RadioChoice.MINI, RadioChoice.of("UV5R-MINI", ""))
        assertEquals(RadioChoice.MINI, RadioChoice.of(null, ""))
    }
}
