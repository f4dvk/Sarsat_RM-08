package fr.f4dvk.rd55sstv

import fr.f4dvk.rd55sstv.link.Proto
import fr.f4dvk.rd55sstv.sat.SatData
import fr.f4dvk.rd55sstv.sat.SatEntry
import fr.f4dvk.rd55sstv.sat.SatTx
import org.json.JSONObject
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.time.LocalDate

/** Les satellites : lecture des TLE et de SatNOGS, table du poste (core/sattable.h). */
class SatDataTest {
    private val tleText = """
OSCAR 7 (AO-7)          
1 07530U 74089B   26340.52923763 -.00000030  00000+0  10235-3 0  9992
2 07530 101.9855 355.5406 0012327 161.5768   4.9073 12.53700915382114
ISS (ZARYA)             
1 25544U 98067A   26340.87495859  .00009517  00000+0  17591-3 0  9997
2 25544  51.6298 165.4565 0007368 102.6523 257.5290 15.49758380598527
SAUDISAT 1C (SO-50)     
1 27607U 02058C   26338.94303169  .00001003  00000+0  13563-3 0  9998
2 27607  64.5525 320.5445 0066259 230.7916 128.7296 14.83382634289781
DIWATA-2B               
1 43678U 18084H   26340.92604372  .00003071  00000+0  24534-3 0  9998
2 43678  98.1190 184.7439 0011147 324.6898  35.3586 15.01023307442123
BROKEN
1 99999U 98067A   26340.87495859  .00009517  00000+0  17591-3 0  9990
2 99999  51.6298 165.4565 0007368 102.6523 257.5290 15.49758380598527
""".trimIndent()

    @Test
    fun tle() {
        val l = SatData.parseTle(tleText)
        assertEquals(listOf(7530, 25544, 27607, 43678), l.map { it.norad })    // checksum faux : écarté
        val iss = l[1]
        val day0 = LocalDate.of(2026, 1, 1).toEpochDay()
        assertEquals((day0 + 339.87495859) * 86400.0, iss.epoch, 1e-3)
        assertEquals(0.17591e-3, iss.bstar, 1e-12)
        assertEquals(51.6298, iss.inclination, 1e-9)
        assertEquals(0.0007368, iss.eccentricity, 1e-12)
        assertEquals(15.49758380, iss.meanMotion, 1e-8)
        assertEquals(-3.0e-6, SatData.expField("-30000-5"), 1e-15)
        assertEquals(0.0, SatData.expField(" 00000+0"), 0.0)
    }

    @Test
    fun merge() {
        // l'AMSAT (fin de ligne Windows, « 00000-0 ») : ISS plus ancienne, PO-101 plus ancienne,
        // un satellite qu'elle est seule à donner
        val amsat = "ISS\r\n" +
            "1 25544U 98067A   26340.68150793  .00008806  00000-0  16342-3 0  9995\r\n" +
            "2 25544  51.6301 166.4151 0007316 101.7920 258.3889 15.49753518598495\r\n" +
            "PO-101\r\n" +
            "1 43678U 18084H   26340.79271929  .00002963  00000-0  23687-3 0  9999\r\n" +
            "2 43678  98.1190 184.6045 0011157 325.2020  34.8472 15.01022136442105\r\n" +
            "AO-07\r\n" +
            "1 07530U 74089B   26340.52923763 -.00000030  00000-0  10235-3 0  9993\r\n" +
            "2 07530 101.9855 355.5406 0012328 161.5768   4.9073 12.53700915382115\r\n"
        val a = SatData.parseTle(amsat)
        assertEquals(listOf(25544, 43678, 7530), a.map { it.norad })
        val c = SatData.parseTle(tleText).filter { it.norad != 7530 }
        val (m, names) = SatData.merge(c, a)
        assertEquals(setOf(25544, 27607, 43678, 7530), m.map { it.norad }.toSet())
        assertEquals("ISS (ZARYA)", m.first { it.norad == 25544 }.name)       // CelesTrak, plus récent
        assertEquals("PO-101", names[43678])
        assertEquals("PO-101", SatData.shortName(names[43678]!!, 43678))
        assertEquals("UmKA 1", SatData.shortName("UmKA 1 (RS40S)", 1))
    }

    @Test
    fun names() {
        assertEquals("ISS", SatData.shortName("ISS (ZARYA)", 25544))
        assertEquals("SO-50", SatData.shortName("SAUDISAT 1C (SO-50)", 27607))
        assertEquals("AO-7", SatData.shortName("OSCAR 7 (AO-7)", 7530))
        assertEquals("DIWATA-2B", SatData.shortName("DIWATA-2B", 43678))
    }

    @Test
    fun satnogs() {
        assertEquals(670, SatData.ctcssOf("Mode V/U FM - Voice Repeater CTCSS 67.0 Hz"))
        assertEquals(0, SatData.ctcssOf("Mode U/V FM Voice (no CTCSS any longer)"))
        val json = """[
 {"norad_cat_id":25544,"alive":true,"status":"active","mode":"FM","type":"Transceiver","description":"Mode V/U FM - Voice Repeater CTCSS 67.0 Hz","uplink_low":145990000,"downlink_low":437800000,"baud":null},
 {"norad_cat_id":25544,"alive":true,"status":"active","mode":"AFSK","type":"Transceiver","description":"Mode V APRS","uplink_low":145825000,"downlink_low":145825000,"baud":1200.0},
 {"norad_cat_id":25544,"alive":true,"status":"active","mode":"QPSK","type":"Transmitter","description":"ISS CCSDS","uplink_low":null,"downlink_low":2265000000,"baud":null},
 {"norad_cat_id":25544,"alive":false,"status":"active","mode":"FM","type":"Transmitter","description":"dead","uplink_low":null,"downlink_low":145800000,"baud":null},
 {"norad_cat_id":43678,"alive":true,"status":"active","mode":"FM","type":"Transceiver","description":"FM VOICE","uplink_low":437500000,"downlink_low":145900000,"baud":null},
 {"norad_cat_id":43678,"alive":true,"status":"active","mode":"CW","type":"Transmitter","description":"CW Beacon","uplink_low":null,"downlink_low":145900000,"baud":null},
 {"norad_cat_id":11111,"alive":true,"status":"active","mode":"FM","type":"Transmitter","description":"x","uplink_low":null,"downlink_low":145900000,"baud":null}
]"""
        val m = SatData.parseSatnogs(json, setOf(25544, 43678))
        assertEquals(setOf(25544, 43678), m.keys)
        val iss = m[25544]!!
        assertEquals(2, iss.size)                               // 2,2 GHz et l'émetteur mort écartés
        assertEquals(SatTx(437800000, 145990000, 670, SatData.MODE_FM, false, "V/U relais"), iss[0])
        assertEquals(SatData.MODE_APRS, iss[1].mode)
        assertEquals("V APRS", iss[1].label)
        assertEquals(1413, m[43678]!![0].ctcss)                 // PO-101 : ton connu
        assertTrue(SatData.workable(iss))
        assertNull(SatData.txOf(JSONObject("""{"alive":true,"status":"active","mode":"FM","downlink_low":null}""")))
    }

    @Test
    fun table() {
        val tles = SatData.parseTle(tleText)
        val txs = mapOf(
            25544 to listOf(SatTx(437800000, 145990000, 670, SatData.MODE_FM, false, "V/U relais"),
                            SatTx(145825000, 145825000, 0, SatData.MODE_APRS, false, "V APRS")),
            27607 to listOf(SatTx(436795000, 145850000, 670, SatData.MODE_FM, false, "V/U relais")),
            43678 to listOf(SatTx(145900000, 437500000, 1413, SatData.MODE_FM, true, "U/V relais")),
            7530 to emptyList())
        val entries = tles.map { t ->
            SatEntry(t, SatData.shortName(t.name, t.norad), txs[t.norad]!!, txs[t.norad]!!, false, true)
        }
        val made = 1796600000L
        val b = SatData.build(entries, made)
        assertEquals(SatData.HEADER + 3 * SatData.RECORD, b.size)          // AO-7 sans fréquence : pas envoyé
        val r = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN)
        assertEquals("SATS", String(b, 0, 4))
        assertEquals(1, b[4].toInt()); assertEquals(3, b[5].toInt())
        assertEquals(SatData.RECORD, r.getShort(6).toInt())
        assertEquals(made.toInt(), r.getInt(8))
        val iss = SatData.HEADER
        assertEquals("ISS", String(b, iss, 3)); assertEquals(0, b[iss + 3].toInt())
        assertEquals(25544, r.getInt(iss + 16))
        assertEquals(tles[1].epoch, r.getDouble(iss + 24), 0.0)
        assertEquals(15.4975838, r.getDouble(iss + 32), 1e-12)
        assertEquals(51.6298f, r.getFloat(iss + 40), 1e-5f)
        assertEquals(2, b[iss + 64].toInt())
        assertEquals(437800000, r.getInt(iss + 72))
        assertEquals(145990000, r.getInt(iss + 76))
        assertEquals(670, r.getShort(iss + 80).toInt())
        assertEquals(SatData.MODE_APRS, b[iss + 72 + 24 + 10].toInt())
        val po = SatData.HEADER + 2 * SatData.RECORD
        assertEquals(1, b[po + 72 + 11].toInt())                            // 12,5 kHz
        // pour le banc du firmware : la table et sa somme de contrôle du lien
        System.getenv("SAT_TABLE_OUT")?.let { out ->
            File(out).writeBytes(b)
            File("$out.crc").writeText(Proto.pictureCrc(b).toString())
        }
    }
}
