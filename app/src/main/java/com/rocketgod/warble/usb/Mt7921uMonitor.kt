package com.rocketgod.warble.usb

import android.content.Context
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbManager
import android.hardware.usb.UsbRequest
import java.nio.ByteBuffer
import java.util.concurrent.TimeoutException

object Mt7921uMonitor {
    @Volatile var running = false; private set
    @Volatile private var stop = false
    @Volatile var captureClients = true
    @Volatile private var epResp: UsbEndpoint? = null

    private class Sighting(val mac: String, var isAp: Boolean) {
        var ssid: String? = null; var bssid: String? = null
        var rssi = -128; var channel = 0; var band = 0
        var good = false
        var hits = 0
        var lastSeen = 0L
        var flock = false
        fun trusted() = good || hits >= 2 || flock
    }
    private val sightings = LinkedHashMap<String, Sighting>()

    private val FRESH_MS get() = (UsbBeast.effectiveSweepMs(HOP, DWELL_MS) * 9 / 5).coerceAtLeast(3000L)
    private const val PRUNE_MS = 60_000L

    private const val REPORT_MS = 10_000L

    private const val NOMINAL_RSSI = -75
    private const val ANT_MASK = 0x3

    private const val TX_TYPE_CMD = 2
    private const val HDR_FORMAT_CMD = 1
    private const val TXD1_LONG_FORMAT = 1 shl 31
    private const val PQ_ID = 0x8000
    private const val PKT_ID = 0xa0
    private const val Q_SET = 1
    private const val EXT_CID = 0xed
    private const val UNI_EXT_ACK = 0x7
    private const val SDIO_TX_BYTES = 0xffff

    private const val CMD_EXT = 0
    private const val CMD_CE = 1
    private const val CMD_UNI = 2
    private const val EXT_MAC_INIT_CTRL = 0x46
    private const val EXT_CHANNEL_SWITCH = 0x08
    private const val UNI_SNIFFER = 0x24
    private const val CE_SET_RX_FILTER = 0x0a
    private const val CBW_20MHZ = 0
    private const val CH_SWITCH_NORMAL = 0
    private const val RXFILTER = (1 shl 31) or (1 shl 6) or (1 shl 5) or (1 shl 2)

    private const val PKT_TYPE_NORMAL = 2
    private const val PKT_TYPE_RX_EVENT = 7
    private const val PKT_TYPE_NORMAL_MCU = 8
    private const val RXD1_GROUP_1 = 1 shl 11
    private const val RXD1_GROUP_2 = 1 shl 12
    private const val RXD1_GROUP_3 = 1 shl 13
    private const val RXD1_GROUP_4 = 1 shl 14
    private const val RXD1_GROUP_5 = 1 shl 15
    private const val RXD1_FCS_ERR = 1 shl 27

    private val HOP = intArrayOf(
        1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
        36, 40, 44, 48, 52, 56, 60, 64,
        100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144,
        149, 153, 157, 161, 165,
        5, 21, 37, 53, 69, 85, 101, 117, 133, 149, 165, 181, 197, 213, 229
    )
    private val HOP_BAND = intArrayOf(
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
        1, 1, 1, 1, 1,
        2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2
    )

    private const val DWELL_MS = 125L
    private fun freqOf(ch: Int, band: Int) = when (band) {
        2 -> 5950 + ch * 5
        1 -> 5000 + ch * 5
        else -> 2407 + ch * 5
    }

    private var seq = 0

    fun abort() { stop = true }

    fun run(ctx: Context, device: UsbDevice, onStatus: (String) -> Unit,
            onFrame: (List<com.rocketgod.warble.scan.RawObservation>) -> Unit) {
        if (running) return
        running = true; stop = false; sightings.clear()
        val mgr = ctx.getSystemService(Context.USB_SERVICE) as UsbManager
        val conn = mgr.openDevice(device) ?: run { onStatus("MT7921AU: couldn't reopen adapter"); running = false; return }
        var epRx: UsbEndpoint? = null; var epCmdOut: UsbEndpoint? = null
        try {
            var intf = device.getInterface(0)
            for (i in 0 until device.interfaceCount) {
                val c = device.getInterface(i)
                if (c.interfaceClass == 0xff) { intf = c; break }
            }
            conn.claimInterface(intf, true)
            val bulkIn = ArrayList<UsbEndpoint>(); val bulkOut = ArrayList<UsbEndpoint>()
            for (i in 0 until intf.endpointCount) {
                val ep = intf.getEndpoint(i)
                if (ep.type == UsbConstants.USB_ENDPOINT_XFER_BULK) {
                    if (ep.direction == UsbConstants.USB_DIR_IN) bulkIn.add(ep) else bulkOut.add(ep)
                }
            }
            epRx = bulkIn.getOrNull(0)
            epResp = bulkIn.getOrNull(1)
            epCmdOut = bulkOut.getOrNull(0)
            if (epRx == null || epCmdOut == null) { BeastDiag.log("MT7921AU: missing bulk endpoints"); onStatus("MT7921AU: no RX endpoint"); return }
            BeastDiag.log("=== MT7921AU bring-up (mt7921u) ===")
            BeastDiag.log("MT7921AU: bulk IN=[${bulkIn.joinToString { "0x%02x".format(it.address) }}] OUT=[${bulkOut.joinToString { "0x%02x".format(it.address) }}]")
            BeastDiag.log("MT7921AU: RX EP=0x%02x  cmd-out EP=0x%02x  cmd-resp EP=%s".format(epRx.address, epCmdOut.address, epResp?.let { "0x%02x".format(it.address) } ?: "none"))

            onStatus("MT7921AU · enabling MAC…")
            mcuCmd(conn, epCmdOut, CMD_EXT, EXT_MAC_INIT_CTRL, byteArrayOf(1, 0, 0, 0), true)

            onStatus("MT7921AU · enabling sniffer…")
            val sniff = ByteArray(12); putLe16(sniff, 6, 8); sniff[8] = 1
            mcuCmd(conn, epCmdOut, CMD_UNI, UNI_SNIFFER, sniff, true)

            val filt = ByteArray(68); filt[4] = 1; putLe32(filt, 8, RXFILTER)
            mcuCmd(conn, epCmdOut, CMD_CE, CE_SET_RX_FILTER, filt, false)

            tuneChannel(conn, epCmdOut, HOP[0], HOP_BAND[0], scan = false)
            BeastDiag.log("MT7921AU: sniffer live — hop set ${HOP.size} ch (2.4+5+6 GHz), start ch ${HOP[0]}")
            onStatus("MT7921AU · live · tri-band monitor")

            rxLoop(conn, epCmdOut, epRx, onFrame, onStatus)
        } catch (e: Exception) {
            BeastDiag.log("MT7921AU: bring-up error — ${e.message}")
            onStatus("MT7921AU: error · ${e.message}")
        } finally {
            runCatching { conn.close() }
            running = false
        }
    }

    private fun tuneChannel(conn: UsbDeviceConnection, ep: UsbEndpoint, ch: Int, band: Int, scan: Boolean) {
        val w = !scan
        val streams = Integer.bitCount(ANT_MASK)
        val sw = ByteArray(76)
        sw[0] = ch.toByte()
        sw[1] = ch.toByte()
        sw[2] = CBW_20MHZ.toByte()
        sw[3] = streams.toByte()
        sw[4] = streams.toByte()
        sw[5] = CH_SWITCH_NORMAL.toByte()
        sw[10] = band.toByte()
        mcuCmd(conn, ep, CMD_EXT, EXT_CHANNEL_SWITCH, sw, w)

        val cfg = ByteArray(20)
        putLe16(cfg, 4, 1)
        putLe16(cfg, 6, 16)
        cfg[10] = (band + 1).toByte()
        cfg[11] = CBW_20MHZ.toByte()
        cfg[12] = ch.toByte()
        cfg[14] = ch.toByte()
        mcuCmd(conn, ep, CMD_UNI, UNI_SNIFFER, cfg, w)
    }

    private class RxState {
        var total = 0L; var bufs = 0L
        var lastLog = 0L; var hopAt = 0L; var lastEmit = 0L; var hopIdx = 0
        fun start() { val t = System.currentTimeMillis(); lastLog = t; hopAt = t; lastEmit = t }
    }

    private fun rxTick(conn: UsbDeviceConnection, epCmd: UsbEndpoint, now: Long, st: RxState,
                       onFrame: (List<com.rocketgod.warble.scan.RawObservation>) -> Unit, onStatus: (String) -> Unit) {
        if (now - st.lastLog > 3000) {
            val shown = sightings.values.filter { it.trusted() && now - it.lastSeen < REPORT_MS }
            val aps = shown.count { it.isAp }; val cli = shown.size - aps
            BeastDiag.log("MT7921AU: RX ${st.bufs} bufs / ${st.total} B ch ${HOP[st.hopIdx]} | ${shown.size} live ($aps AP · $cli client, ${sightings.size} tracked) | ${PmkidCapture.diag()}")
            st.lastLog = now
        }
        if (now - st.lastEmit > 2000) { emitSightings(onFrame); st.lastEmit = now }
        if (now - st.hopAt > UsbBeast.dwell(DWELL_MS)) {
            val ni = UsbBeast.nextHop(st.hopIdx, HOP)
            if (ni != st.hopIdx) { st.hopIdx = ni; runCatching { tuneChannel(conn, epCmd, HOP[st.hopIdx], HOP_BAND[st.hopIdx], scan = true) } }
            val shown = sightings.values.filter { it.trusted() && now - it.lastSeen < REPORT_MS }
            val aps = shown.count { it.isAp }
            MonitorLive.push(onStatus, "MT7921AU", aps, shown.size - aps, HOP[st.hopIdx])
            st.hopAt = now
        }
    }

    private fun rxLoop(conn: UsbDeviceConnection, epCmd: UsbEndpoint, epRx: UsbEndpoint,
                       onFrame: (List<com.rocketgod.warble.scan.RawObservation>) -> Unit, onStatus: (String) -> Unit) {
        val nbuf = 24; val bufSz = 16384
        val buffers = Array(nbuf) { ByteBuffer.allocateDirect(bufSz) }
        val reqs = ArrayList<UsbRequest>(nbuf)
        var initOk = true
        for (i in 0 until nbuf) {
            val r = UsbRequest()
            if (!r.initialize(conn, epRx)) { initOk = false; break }
            r.clientData = i; buffers[i].clear()
            if (!r.queue(buffers[i])) { initOk = false; break }
            reqs.add(r)
        }
        if (!initOk) {
            BeastDiag.log("MT7921AU: async RX unavailable (${reqs.size}/$nbuf reqs) — using synchronous RX")
            reqs.forEach { runCatching { it.cancel() }; runCatching { it.close() } }
            rxLoopSync(conn, epCmd, epRx, onFrame, onStatus)
            return
        }
        BeastDiag.log("MT7921AU: async RX live — $nbuf buffers in flight")
        val scratch = ByteArray(bufSz)
        val st = RxState().apply { start() }
        try {
            while (!stop) {
                val req = try { conn.requestWait(100L) } catch (e: TimeoutException) { null }
                val now = System.currentTimeMillis()
                if (req != null) {
                    val idx = req.clientData as? Int ?: -1
                    if (idx in 0 until nbuf) {
                        val b = buffers[idx]
                        val nbytes = b.position()
                        val parseLen = if (nbytes in 1..bufSz) {
                            st.total += nbytes; st.bufs++
                            b.rewind(); b.get(scratch, 0, nbytes); nbytes
                        } else 0

                        b.clear()
                        if (!runCatching { req.queue(b) }.getOrDefault(false)) {

                            runCatching { req.close() }
                            val nr = UsbRequest()
                            if (runCatching { nr.initialize(conn, epRx) }.getOrDefault(false)) {
                                nr.clientData = idx; b.clear()
                                if (runCatching { nr.queue(b) }.getOrDefault(false)) reqs[idx] = nr
                            }
                        }
                        if (parseLen > 0) runCatching { parseRxBuf(scratch, parseLen) }
                    }
                }
                rxTick(conn, epCmd, now, st, onFrame, onStatus)
            }
        } finally {
            reqs.forEach { runCatching { it.cancel() }; runCatching { it.close() } }
        }
        emitSightings(onFrame)
        BeastDiag.log("MT7921AU: RX loop stopped (${st.total} B total)")
    }

    private fun rxLoopSync(conn: UsbDeviceConnection, epCmd: UsbEndpoint, epRx: UsbEndpoint,
                           onFrame: (List<com.rocketgod.warble.scan.RawObservation>) -> Unit, onStatus: (String) -> Unit) {
        val buf = ByteArray(16384)
        val st = RxState().apply { start() }
        while (!stop) {
            val n = conn.bulkTransfer(epRx, buf, buf.size, 500)
            val now = System.currentTimeMillis()
            if (n > 0) {
                st.total += n; st.bufs++
                runCatching { parseRxBuf(buf, n) }
            }
            rxTick(conn, epCmd, now, st, onFrame, onStatus)
        }
        emitSightings(onFrame)
        BeastDiag.log("MT7921AU: RX loop stopped (${st.total} B total)")
    }

    private fun parseRxBuf(b: ByteArray, n: Int) {
        var off = 0
        while (off + 24 <= n) {
            val rxd0 = le32(b, off)
            val entryLen = rxd0 and 0xffff
            if (entryLen < 24 || off + entryLen > n) break
            var type = (rxd0 ushr 27) and 0x1f
            val flag = (rxd0 ushr 16) and 0xf
            if (type == PKT_TYPE_RX_EVENT && flag == 0x1) type = PKT_TYPE_NORMAL_MCU
            if (type == PKT_TYPE_NORMAL || type == PKT_TYPE_NORMAL_MCU) runCatching { parseRxFrame(b, off, off + entryLen) }
            off += (entryLen + 3) and 3.inv()
        }
    }

    private fun parseRxFrame(b: ByteArray, start: Int, end: Int) {
        fun u8(i: Int) = b[i].toInt() and 0xff
        val rxd1 = le32(b, start + 4)
        val rxd2 = le32(b, start + 8)
        val rxd3 = le32(b, start + 12)
        val good = (rxd1 and RXD1_FCS_ERR) == 0

        val chfreq = (rxd3 ushr 8) and 0xff
        val band: Int; val ch: Int
        when {
            chfreq > 180 -> { band = 2; ch = (chfreq - 181) * 4 + 1 }
            chfreq > 14 -> { band = 1; ch = chfreq }
            else -> { band = 0; ch = chfreq }
        }

        var p = start + 24
        if ((rxd1 and RXD1_GROUP_4) != 0) p += 16
        if ((rxd1 and RXD1_GROUP_1) != 0) p += 16
        if ((rxd1 and RXD1_GROUP_2) != 0) p += 8
        var rssi = NOMINAL_RSSI
        if ((rxd1 and RXD1_GROUP_3) != 0) {
            val g3 = p
            var rcpiOff = g3 + 4
            p += 8
            if ((rxd1 and RXD1_GROUP_5) != 0) { rcpiOff = g3 + 32; p += 72 }
            if (rcpiOff + 4 <= end) {
                val v1 = le32(b, rcpiOff)
                var best = -128
                for (i in 0 until Integer.bitCount(ANT_MASK)) {
                    val dbm = (((v1 ushr (8 * i)) and 0xff) - 220) / 2
                    if (dbm < 0 && dbm > best) best = dbm
                }
                if (best > -128) rssi = best
            }
        }
        val removePad = (rxd2 ushr 14) and 0x3
        val d = p + 2 * removePad
        if (d + 24 > end) return

        fun mac(at: Int) = (at until at + 6).joinToString(":") { "%02x".format(u8(it)) }
        fun isReal(m: String) = m != "ff:ff:ff:ff:ff:ff" && m != "00:00:00:00:00:00" &&
            !m.startsWith("01:00:5e") && !m.startsWith("33:33") && !m.startsWith("01:80:c2")
        fun readSsid(from: Int): String? {
            var i = from
            while (i + 2 <= end) {
                val tag = u8(i); val tl = u8(i + 1)
                if (i + 2 + tl > end) break
                if (tag == 0) return String(b, i + 2, tl, Charsets.UTF_8).trim()
                i += 2 + tl
            }
            return null
        }
        fun touch(m: String, ap: Boolean, goodFrame: Boolean): Sighting? {
            if (!isReal(m)) return null
            val s = sightings.getOrPut(m) { Sighting(m, ap) }
            s.hits++
            if (goodFrame) s.good = true
            if (rssi > s.rssi) s.rssi = rssi
            s.channel = ch; s.band = band
            s.lastSeen = System.currentTimeMillis()
            return s
        }
        val fc = u8(d); val ftype = (fc shr 2) and 3; val sub = (fc shr 4) and 0xF
        val fc1 = u8(d + 1); val toDs = fc1 and 0x01; val fromDs = (fc1 shr 1) and 0x01
        val a1 = d + 4; val a2 = d + 10; val a3 = d + 16
        when (ftype) {
            0 -> when (sub) {
                8, 5 -> {
                    val ssid = readSsid(d + 36)
                    if (good || cleanSsid(ssid)) touch(mac(a3), ap = true, goodFrame = good)?.let {
                        if (ssid != null && it.ssid == null) it.ssid = ssid
                    }
                }
                4 -> {
                    if (good && com.rocketgod.warble.classify.NotableDevices.isFlockWildcardProbe(mac(a2), readSsid(d + 24)))
                        touch(mac(a2), ap = true, goodFrame = true)?.let { it.flock = true }
                    if (good && captureClients) touch(mac(a2), ap = false, goodFrame = true)
                }
                0, 1, 2, 3, 10, 11, 12 -> if (good && captureClients) touch(mac(a2), ap = false, goodFrame = true)?.let { it.bssid = mac(a3) }
            }
            2 -> {
                if (good) PmkidCapture.scan(b, d, end, 0, ch, rssi) { m -> sightings[m]?.ssid }
                if (good && captureClients) when {
                    toDs == 1 && fromDs == 0 -> touch(mac(a2), ap = false, goodFrame = true)?.let { it.bssid = mac(a1) }
                    toDs == 0 && fromDs == 1 -> touch(mac(a1), ap = false, goodFrame = true)?.let { it.bssid = mac(a2) }
                    toDs == 0 && fromDs == 0 -> { touch(mac(a2), ap = false, goodFrame = true)?.let { it.bssid = mac(a3) }; touch(mac(a1), ap = false, goodFrame = true) }
                    else -> touch(mac(a2), ap = false, goodFrame = true)
                }
            }
            1 -> if (good && captureClients && (sub == 11 || sub == 10)) touch(mac(a2), ap = false, goodFrame = true)
        }
    }

    private fun cleanSsid(s: String?): Boolean {
        if (s.isNullOrEmpty() || s.length > 32) return false
        return s.none { it.code == 0xFFFD || it.isISOControl() }
    }

    private fun emitSightings(onFrame: (List<com.rocketgod.warble.scan.RawObservation>) -> Unit) {
        val now = System.currentTimeMillis()
        UsbBeast.seenWindowMs = FRESH_MS
        UsbBeast.defaultDwellMs = DWELL_MS.toInt()
        val batch = sightings.values.filter { it.trusted() && now - it.lastSeen < FRESH_MS }.map { s ->
            com.rocketgod.warble.scan.RawObservation(
                key = s.mac,
                type = com.rocketgod.warble.model.SignalType.WIFI,
                name = s.ssid,
                rssi = s.rssi.coerceIn(-120, -20),
                channel = if (s.channel > 0) s.channel else null,
                frequency = if (s.channel > 0) freqOf(s.channel, s.band) else null,
                viaMonitor = true,
                wifiClient = !s.isAp,
                flockProbe = s.flock
            )
        }
        sightings.entries.removeAll { now - it.value.lastSeen > PRUNE_MS }
        if (batch.isNotEmpty()) onFrame(batch)
    }

    private fun mcuCmd(conn: UsbDeviceConnection, ep: UsbEndpoint, kind: Int, id: Int, payload: ByteArray, waitResp: Boolean) {
        seq = (seq + 1) and 0xf; if (seq == 0) seq = 1
        val hdr = if (kind == CMD_UNI) 48 else 64
        val body = ByteArray(hdr + payload.size)
        putLe32(body, 0, (0x20 shl 25) or (TX_TYPE_CMD shl 23) or (body.size and 0xffff))
        putLe32(body, 4, TXD1_LONG_FORMAT or (HDR_FORMAT_CMD shl 16))
        putLe16(body, 32, (body.size - 32) and 0xffff)
        when (kind) {
            CMD_UNI -> { putLe16(body, 34, id and 0xffff); body[37] = PKT_ID.toByte(); body[39] = seq.toByte(); body[43] = UNI_EXT_ACK.toByte() }
            CMD_EXT -> { putLe16(body, 34, PQ_ID); body[36] = EXT_CID.toByte(); body[37] = PKT_ID.toByte(); body[38] = Q_SET.toByte(); body[39] = seq.toByte(); body[41] = id.toByte(); body[43] = 1 }
            else -> { putLe16(body, 34, PQ_ID); body[36] = id.toByte(); body[37] = PKT_ID.toByte(); body[38] = Q_SET.toByte(); body[39] = seq.toByte() }
        }
        if (payload.isNotEmpty()) payload.copyInto(body, hdr)
        val buf = ByteArray((4 + body.size + 3) and 3.inv())
        putLe32(buf, 0, body.size and SDIO_TX_BYTES)
        body.copyInto(buf, 4)
        conn.bulkTransfer(ep, buf, buf.size, 1000)
        if (waitResp) {
            val rep = epResp
            if (rep != null) conn.bulkTransfer(rep, ByteArray(1600), 1600, 300) else sleep(10)
        }
    }

    private fun putLe32(b: ByteArray, i: Int, v: Int) { b[i] = v.toByte(); b[i+1] = (v ushr 8).toByte(); b[i+2] = (v ushr 16).toByte(); b[i+3] = (v ushr 24).toByte() }
    private fun putLe16(b: ByteArray, i: Int, v: Int) { b[i] = v.toByte(); b[i+1] = (v ushr 8).toByte() }
    private fun le32(b: ByteArray, i: Int): Int = (b[i].toInt() and 0xff) or ((b[i+1].toInt() and 0xff) shl 8) or ((b[i+2].toInt() and 0xff) shl 16) or ((b[i+3].toInt() and 0xff) shl 24)
    private fun sleep(ms: Int) = try { Thread.sleep(ms.toLong()) } catch (_: InterruptedException) {}
}
