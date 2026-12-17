package com.rocketgod.warble.usb

import android.content.Context
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbEndpoint
import android.hardware.usb.UsbManager

object Mt7921uLoader {

    private const val OUT_VENDOR = 0x5f
    private const val IN_VENDOR = 0xdf
    private const val OUT_UHW = 0x5e
    private const val IN_UHW = 0xde

    private const val DEV_MODE = 0x01
    private const val WRITE = 0x02
    private const val POWER_ON = 0x04
    private const val READ_EXT = 0x63
    private const val WRITE_EXT = 0x66

    private const val HW_CHIPID = 0x70010200
    private const val HW_REV = 0x70010204
    private const val CONN_ON_MISC = 0x7c0600f0
    private const val FW_PWR_ON = 0x1
    private const val FW_N9_RDY = 0x3

    private const val UWFDMA0_GLO_CFG = 0x7c024208
    private const val TX_RING_EXT_CTRL = 0x7c024600
    private const val DMASHDL_REFILL = 0x7c026010
    private const val DMASHDL_PAGE = 0x7c02600c
    private const val DMASHDL_PKT_MAX_SIZE = 0x7c02601c
    private const val DMASHDL_GROUP_QUOTA = 0x7c026020
    private const val DMASHDL_Q_MAP = 0x7c026060
    private const val DMASHDL_SCHED_SET = 0x7c026070
    private const val WFDMA_DUMMY_CR = 0x54000120
    private const val WFDMA_NEED_REINIT = 1 shl 1
    private const val WFDMA_HOST_CONFIG = 0x7c027030
    private const val RXEVT_EP4_EN = 1 shl 6
    private const val UDMA_WLCFG_0 = 0x74000018
    private const val UDMA_WLCFG_1 = 0x7400000c
    private const val UDMA_TX_QSEL = 0x74000008
    private const val FW_DL_EN = 1 shl 3
    private const val EPCTL_CSR_EP_RST_OPT = 0x74011890
    private const val CONN_INFRA_STATUS = 0x74000a20
    private const val WFSYS_INIT_DONE = 1 shl 22
    private const val CONN_INFRA_STATUS_SEL = 0x74000a24
    private const val CBTOP_RGU_WF_SUBSYS_RST = 0x70002600
    private const val WF_WHOLE_PATH = 1 shl 0

    private const val GLO_OMIT_RX_INFO = 1 shl 27
    private const val GLO_OMIT_TX_INFO = 1 shl 28
    private const val GLO_OMIT_RX_INFO_PFET2 = 1 shl 21
    private const val GLO_FW_DWLD_BYPASS = 1 shl 9
    private const val GLO_TX_DMA_EN = 1 shl 0
    private const val GLO_RX_DMA_EN = 1 shl 2
    private const val GLO_RX_DMA_BUSY = 1 shl 3
    private const val WL_RX_EN = 1 shl 22
    private const val WL_TX_EN = 1 shl 23
    private const val WL_RX_MPSZ_PAD0 = 1 shl 18
    private const val WL_TICK_1US_EN = 1 shl 20
    private const val WL_TX_TMOUT_LMT = 0x0fffff00
    private const val WL_TX_TMOUT_FUNC_EN = 1 shl 16
    private const val WL_RX_AGG_TO_LMT = 0x0000ffff
    private const val WL_RX_AGG_PKT_LMT = 0x000000ff
    private const val WL_RX_FLUSH = 1 shl 19
    private const val WL_RX_BUSY = 1 shl 30
    private const val WL_TX_BUSY = 1 shl 31
    private const val TX_TIMEOUT_LIMIT = 50000

    private const val TX_TYPE_CMD = 2
    private const val HDR_FORMAT_CMD = 1
    private const val TXD1_LONG_FORMAT = 1 shl 31
    private const val PQ_ID = 0x8000
    private const val PKT_ID = 0xa0
    private const val Q_NA = 3
    private const val SDIO_TX_BYTES = 0xffff

    private const val TARGET_ADDRESS_LEN_REQ = 0x01
    private const val FW_START_REQ = 0x02
    private const val PATCH_START_REQ = 0x05
    private const val PATCH_FINISH_REQ = 0x07
    private const val PATCH_SEM_CONTROL = 0x10
    private const val DL_MODE_NEED_RSP = 1 shl 31
    private const val FW_START_OVERRIDE = 1 shl 0
    private const val PATCH_SEM_RELEASE = 0
    private const val PATCH_SEM_GET = 1
    private const val PATCH_IS_DL = 1
    private const val PATCH_NOT_DL_SEM_SUCCESS = 2

    private const val SCATTER_MAX = 4096

    private var seq = 0

    fun upload(ctx: Context, device: UsbDevice, onStatus: (String) -> Unit): Boolean {
        val mgr = ctx.getSystemService(Context.USB_SERVICE) as UsbManager
        val conn = mgr.openDevice(device) ?: run { onStatus("MT7921AU: couldn't open adapter"); return false }
        return try {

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
            val epCmdOut = bulkOut.getOrNull(0)
            val epFwOut = bulkOut.getOrNull(1) ?: epCmdOut
            val epRx = bulkIn.getOrNull(0)
            val epResp = bulkIn.getOrNull(1)
            if (epCmdOut == null || epFwOut == null || epRx == null) { BeastDiag.log("MT7921AU: missing bulk endpoints"); onStatus("MT7921AU: no bulk endpoint"); return false }
            BeastDiag.log("=== MT7921AU firmware load (mt7921u) ===")
            BeastDiag.log("MT7921AU: bulk IN=[${bulkIn.joinToString { "0x%02x".format(it.address) }}] OUT=[${bulkOut.joinToString { "0x%02x".format(it.address) }}]")

            BeastDiag.log("MT7921AU: HW_CHIPID=0x%08x HW_REV=0x%08x".format(regRd(conn, HW_CHIPID), regRd(conn, HW_REV)))

            val misc = regRd(conn, CONN_ON_MISC)
            if ((misc and FW_N9_RDY) == FW_N9_RDY) {
                BeastDiag.log("MT7921AU: N9 already ready (0x%08x) — wfsys reset".format(misc))
                onStatus("MT7921AU · resetting subsystem…")
                if (!wfsysReset(conn)) BeastDiag.log("MT7921AU: wfsys reset timeout (continuing)")
            }

            onStatus("MT7921AU · powering on radio…")
            powerOn(conn)
            if (!poll(conn, CONN_ON_MISC, FW_PWR_ON, FW_PWR_ON, 500)) {
                BeastDiag.log("MT7921AU: power-on timeout (0x%08x)".format(regRd(conn, CONN_ON_MISC)))
                onStatus("MT7921AU: power-on failed"); return false
            }
            BeastDiag.log("MT7921AU: FW_PWR_ON ✓")

            val patch = ctx.assets.open("WIFI_MT7961_patch_mcu_1_2_hdr.bin").use { it.readBytes() }
            val fw = ctx.assets.open("WIFI_RAM_CODE_MT7961_1.bin").use { it.readBytes() }
            if (patch.size < 96 || fw.size < 76) {
                onStatus("MT7921AU: firmware assets missing/short"); return false
            }

            dmaInit(conn)
            regSet(conn, UDMA_TX_QSEL, FW_DL_EN)

            if (!loadPatch(conn, epCmdOut, epFwOut, epRx, epResp, patch, onStatus)) { regClear(conn, UDMA_TX_QSEL, FW_DL_EN); return false }
            if (!loadRam(conn, epCmdOut, epFwOut, epRx, epResp, fw, onStatus)) { regClear(conn, UDMA_TX_QSEL, FW_DL_EN); return false }

            regClear(conn, UDMA_TX_QSEL, FW_DL_EN)
            BeastDiag.log("MT7921AU: firmware RUNNING ✓ (patch + WM loaded)")
            onStatus("MT7921AU: firmware running · monitor init next")
            true
        } catch (e: Exception) {
            BeastDiag.log("MT7921AU: load error — ${e.message}")
            onStatus("MT7921AU: load error · ${e.message}")
            false
        } finally {
            runCatching { conn.close() }
        }
    }

    private fun dmaInit(conn: UsbDeviceConnection) {
        val pref = arrayOf(0 to 0x080, 1 to 0x0c0, 2 to 0x100, 3 to 0x140, 4 to 0x180, 16 to 0x280, 17 to 0x2c0)
        for ((idx, base) in pref)
            regRmw(conn, TX_RING_EXT_CTRL + (idx shl 2), 0x000000ff or 0xffff0000.toInt(), (4 and 0xff) or ((base shl 16) and 0xffff0000.toInt()))
        regClear(conn, UWFDMA0_GLO_CFG, GLO_OMIT_RX_INFO)
        regSet(conn, UWFDMA0_GLO_CFG, GLO_OMIT_TX_INFO or GLO_OMIT_RX_INFO_PFET2 or GLO_FW_DWLD_BYPASS or GLO_TX_DMA_EN or GLO_RX_DMA_EN)
        regRmw(conn, DMASHDL_REFILL, 0xffff0000.toInt(), 0xffe00000.toInt())
        regClear(conn, DMASHDL_PAGE, 1 shl 16)
        regRmw(conn, DMASHDL_PKT_MAX_SIZE, 0x0fff or 0x0fff0000, 1)
        for (i in 0 until 5) regWr(conn, DMASHDL_GROUP_QUOTA + (i shl 2), 0x3 or (0xfff shl 16))
        for (i in 5 until 16) regWr(conn, DMASHDL_GROUP_QUOTA + (i shl 2), 0)
        regWr(conn, DMASHDL_Q_MAP + 0, 0x32013201)
        regWr(conn, DMASHDL_Q_MAP + 4, 0x32013201)
        regWr(conn, DMASHDL_Q_MAP + 8, 0x55555444)
        regWr(conn, DMASHDL_Q_MAP + 12, 0x55555444)
        regWr(conn, DMASHDL_SCHED_SET + 0, 0x76540132)
        regWr(conn, DMASHDL_SCHED_SET + 4, 0xFEDCBA98.toInt())
        regSet(conn, WFDMA_DUMMY_CR, WFDMA_NEED_REINIT)

        regClear(conn, UDMA_WLCFG_0, WL_RX_FLUSH)
        regSet(conn, UDMA_WLCFG_0, WL_RX_EN or WL_TX_EN or WL_RX_MPSZ_PAD0 or WL_TICK_1US_EN)
        regRmw(conn, UDMA_WLCFG_1, WL_TX_TMOUT_LMT, (TX_TIMEOUT_LIMIT shl 8) and WL_TX_TMOUT_LMT)
        regSet(conn, UDMA_WLCFG_0, WL_TX_TMOUT_FUNC_EN)
        regClear(conn, UDMA_WLCFG_0, WL_RX_AGG_TO_LMT)
        regClear(conn, UDMA_WLCFG_1, WL_RX_AGG_PKT_LMT)

        if (poll(conn, UWFDMA0_GLO_CFG, GLO_RX_DMA_BUSY, 0, 1000)) {
            regClear(conn, UWFDMA0_GLO_CFG, GLO_RX_DMA_EN)
            regSet(conn, WFDMA_HOST_CONFIG, RXEVT_EP4_EN)
            regSet(conn, UWFDMA0_GLO_CFG, GLO_RX_DMA_EN)
        } else BeastDiag.log("MT7921AU: RX DMA busy before ep4 route (continuing)")

        uhwWr(conn, EPCTL_CSR_EP_RST_OPT, uhwRd(conn, EPCTL_CSR_EP_RST_OPT) and (0x3f0 or 0x700000).inv())
        BeastDiag.log("MT7921AU: WFDMA/UDMA init done")
    }

    private fun wfsysReset(conn: UsbDeviceConnection): Boolean {
        regSet(conn, UDMA_WLCFG_0, WL_RX_FLUSH)
        poll(conn, UDMA_WLCFG_0, WL_RX_BUSY or WL_TX_BUSY, 0, 1000)
        uhwWr(conn, EPCTL_CSR_EP_RST_OPT, uhwRd(conn, EPCTL_CSR_EP_RST_OPT) and (0x3f0 or 0x700000).inv())
        uhwWr(conn, CBTOP_RGU_WF_SUBSYS_RST, uhwRd(conn, CBTOP_RGU_WF_SUBSYS_RST) or WF_WHOLE_PATH); sleep(1)
        uhwWr(conn, CBTOP_RGU_WF_SUBSYS_RST, uhwRd(conn, CBTOP_RGU_WF_SUBSYS_RST) and WF_WHOLE_PATH.inv())
        uhwWr(conn, CONN_INFRA_STATUS_SEL, 0)
        for (i in 0 until 2) {
            if ((uhwRd(conn, CONN_INFRA_STATUS) and WFSYS_INIT_DONE) == WFSYS_INIT_DONE) return true
            sleep(100)
        }
        return false
    }

    private fun loadPatch(
        conn: UsbDeviceConnection, epCmdOut: UsbEndpoint, epFwOut: UsbEndpoint, epRx: UsbEndpoint, epResp: UsbEndpoint?,
        patch: ByteArray, onStatus: (String) -> Unit
    ): Boolean {
        onStatus("MT7921AU · uploading ROM patch…")
        val semReq = ByteArray(4); putLe32(semReq, 0, PATCH_SEM_GET)
        val semEv = downloadCmd(conn, epCmdOut, epRx, epResp, PATCH_SEM_CONTROL, semReq)
        when (if (semEv != null && semEv.size > 32) semEv[32].toInt() and 0xff else -1) {
            PATCH_IS_DL -> { BeastDiag.log("MT7921AU: patch already downloaded"); return true }
            PATCH_NOT_DL_SEM_SUCCESS -> {}
            else -> BeastDiag.log("MT7921AU: patch semaphore unexpected (continuing)")
        }

        val nRegion = be32(patch, 44)
        BeastDiag.log("MT7921AU: ROM patch build='${asciiz(patch, 0, 16)}' regions=$nRegion")
        for (i in 0 until nRegion) {
            val o = 96 + i * 64
            if (o + 64 > patch.size) { BeastDiag.log("MT7921AU: patch section $i out of range"); return false }
            if ((be32(patch, o) and 0xffff) != 0x2) { BeastDiag.log("MT7921AU: patch sec $i not INFO"); return false }
            val offs = be32(patch, o + 4); val addr = be32(patch, o + 12); val len = be32(patch, o + 16)
            if (offs + len > patch.size) { BeastDiag.log("MT7921AU: patch sec $i data out of range"); return false }
            if (!initDownload(conn, epCmdOut, epRx, epResp, addr, len, DL_MODE_NEED_RSP)) { BeastDiag.log("MT7921AU: patch init-download failed"); return false }
            sendData(conn, epFwOut, patch, offs, len)
            BeastDiag.log("MT7921AU: patch sec $i uploaded $len B -> 0x%08x".format(addr))
        }
        downloadCmd(conn, epCmdOut, epRx, epResp, PATCH_FINISH_REQ, ByteArray(4))
        val relReq = ByteArray(4); putLe32(relReq, 0, PATCH_SEM_RELEASE)
        downloadCmd(conn, epCmdOut, epRx, epResp, PATCH_SEM_CONTROL, relReq)
        BeastDiag.log("MT7921AU: ROM patch applied ✓")
        return true
    }

    private fun loadRam(
        conn: UsbDeviceConnection, epCmdOut: UsbEndpoint, epFwOut: UsbEndpoint, epRx: UsbEndpoint, epResp: UsbEndpoint?,
        fw: ByteArray, onStatus: (String) -> Unit
    ): Boolean {
        onStatus("MT7921AU · uploading WM firmware…")
        val t = fw.size - 36
        val nRegion = fw[t + 2].toInt() and 0xff
        BeastDiag.log("MT7921AU: WM firmware fw_ver='${asciiz(fw, t + 8, 10)}' regions=$nRegion")

        var offset = 0; var override = 0; var haveOverride = false
        for (i in 0 until nRegion) {
            val o = t - (nRegion - i) * 40
            if (o < 0) { BeastDiag.log("MT7921AU: ram region $i out of range"); return false }
            val addr = le32(fw, o + 16); val len = le32(fw, o + 20); val feat = fw[o + 24].toInt() and 0xff
            if ((feat and 0x40) != 0) { offset += len; continue }
            if ((feat and 0x20) != 0) { override = addr; haveOverride = true }
            if (offset + len > t) { BeastDiag.log("MT7921AU: ram region $i data out of range"); return false }
            if (!initDownload(conn, epCmdOut, epRx, epResp, addr, len, DL_MODE_NEED_RSP)) { BeastDiag.log("MT7921AU: ram init-download failed at $i"); return false }
            sendData(conn, epFwOut, fw, offset, len)
            BeastDiag.log("MT7921AU: ram region $i uploaded $len B -> 0x%08x".format(addr))
            offset += len
        }
        val startReq = ByteArray(8)
        putLe32(startReq, 0, if (haveOverride) FW_START_OVERRIDE else 0)
        putLe32(startReq, 4, if (haveOverride) override else 0)
        downloadCmd(conn, epCmdOut, epRx, epResp, FW_START_REQ, startReq, 2000)
        BeastDiag.log("MT7921AU: WM firmware started ✓ (override=%b 0x%08x)".format(haveOverride, override))
        return true
    }

    private fun initDownload(
        conn: UsbDeviceConnection, epCmdOut: UsbEndpoint, epRx: UsbEndpoint, epResp: UsbEndpoint?, addr: Int, len: Int, mode: Int
    ): Boolean {
        val req = ByteArray(12)
        putLe32(req, 0, addr); putLe32(req, 4, len); putLe32(req, 8, mode)
        val cmd = if (addr == 0x900000) PATCH_START_REQ else TARGET_ADDRESS_LEN_REQ
        return downloadCmd(conn, epCmdOut, epRx, epResp, cmd, req) != null
    }

    private fun sendData(conn: UsbDeviceConnection, out: UsbEndpoint, src: ByteArray, srcOff: Int, dataLen: Int) {
        var pos = 0
        while (pos < dataLen) {
            val len = minOf(dataLen - pos, SCATTER_MAX)
            val buf = ByteArray((4 + len + 3) and 3.inv())
            putLe32(buf, 0, len and SDIO_TX_BYTES)
            System.arraycopy(src, srcOff + pos, buf, 4, len)
            conn.bulkTransfer(out, buf, buf.size, 1000)
            pos += len
        }
    }

    private fun downloadCmd(
        conn: UsbDeviceConnection, epCmdOut: UsbEndpoint, epRx: UsbEndpoint, epResp: UsbEndpoint?, cmd: Int, payload: ByteArray, timeoutMs: Int = 1000
    ): ByteArray? {
        val s = mcuCmd(conn, epCmdOut, cmd, payload)
        var ev = readEvent(conn, epRx, epResp, timeoutMs)
        if (ev != null && (ev.size <= 29 || (ev[29].toInt() and 0xff) != s)) ev = readEvent(conn, epRx, epResp, 300) ?: ev
        return ev
    }

    private fun mcuCmd(conn: UsbDeviceConnection, out: UsbEndpoint, cmd: Int, payload: ByteArray): Int {
        seq = (seq + 1) and 0xf; if (seq == 0) seq = 1
        val body = ByteArray(64 + payload.size)
        putLe32(body, 0, (0x20 shl 25) or (TX_TYPE_CMD shl 23) or (body.size and 0xffff))
        putLe32(body, 4, TXD1_LONG_FORMAT or (HDR_FORMAT_CMD shl 16))
        putLe16(body, 32, (body.size - 32) and 0xffff)
        putLe16(body, 34, PQ_ID)
        body[36] = cmd.toByte(); body[37] = PKT_ID.toByte(); body[38] = Q_NA.toByte(); body[39] = seq.toByte()
        if (payload.isNotEmpty()) payload.copyInto(body, 64)
        val buf = ByteArray((4 + body.size + 3) and 3.inv())
        putLe32(buf, 0, body.size and SDIO_TX_BYTES)
        body.copyInto(buf, 4)
        conn.bulkTransfer(out, buf, buf.size, 1000)
        return seq
    }

    private fun readEvent(conn: UsbDeviceConnection, epRx: UsbEndpoint, epResp: UsbEndpoint?, timeoutMs: Int): ByteArray? {
        val buf = ByteArray(1600)
        val end = System.currentTimeMillis() + timeoutMs
        while (System.currentTimeMillis() < end) {
            if (epResp != null) { val n = conn.bulkTransfer(epResp, buf, buf.size, 150); if (n >= 36) return buf.copyOf(n) }
            val n = conn.bulkTransfer(epRx, buf, buf.size, 150); if (n >= 36) return buf.copyOf(n)
        }
        return null
    }

    private fun regWr(conn: UsbDeviceConnection, addr: Int, v: Int) {
        val b = ByteArray(4); putLe32(b, 0, v)
        conn.controlTransfer(OUT_VENDOR, WRITE_EXT, (addr ushr 16) and 0xffff, addr and 0xffff, b, 4, 1000)
    }
    private fun regRd(conn: UsbDeviceConnection, addr: Int): Int {
        val b = ByteArray(4)
        val n = conn.controlTransfer(IN_VENDOR, READ_EXT, (addr ushr 16) and 0xffff, addr and 0xffff, b, 4, 1000)
        return if (n == 4) le32(b, 0) else 0
    }
    private fun regSet(conn: UsbDeviceConnection, addr: Int, bits: Int) = regWr(conn, addr, regRd(conn, addr) or bits)
    private fun regClear(conn: UsbDeviceConnection, addr: Int, bits: Int) = regWr(conn, addr, regRd(conn, addr) and bits.inv())
    private fun regRmw(conn: UsbDeviceConnection, addr: Int, mask: Int, v: Int) = regWr(conn, addr, (regRd(conn, addr) and mask.inv()) or v)

    private fun uhwWr(conn: UsbDeviceConnection, addr: Int, v: Int) {
        val b = ByteArray(4); putLe32(b, 0, v)
        conn.controlTransfer(OUT_UHW, WRITE, (addr ushr 16) and 0xffff, addr and 0xffff, b, 4, 1000)
    }
    private fun uhwRd(conn: UsbDeviceConnection, addr: Int): Int {
        val b = ByteArray(4)
        val n = conn.controlTransfer(IN_UHW, DEV_MODE, (addr ushr 16) and 0xffff, addr and 0xffff, b, 4, 1000)
        return if (n == 4) le32(b, 0) else 0
    }
    private fun powerOn(conn: UsbDeviceConnection) {
        conn.controlTransfer(OUT_VENDOR, POWER_ON, 0x0, 0x1, null, 0, 1000)
    }
    private fun poll(conn: UsbDeviceConnection, addr: Int, mask: Int, want: Int, ms: Int): Boolean {
        val end = System.currentTimeMillis() + ms
        do { if ((regRd(conn, addr) and mask) == want) return true; sleep(1) } while (System.currentTimeMillis() < end)
        return false
    }

    private fun putLe32(b: ByteArray, i: Int, v: Int) {
        b[i] = v.toByte(); b[i + 1] = (v ushr 8).toByte(); b[i + 2] = (v ushr 16).toByte(); b[i + 3] = (v ushr 24).toByte()
    }
    private fun putLe16(b: ByteArray, i: Int, v: Int) { b[i] = v.toByte(); b[i + 1] = (v ushr 8).toByte() }
    private fun le32(b: ByteArray, i: Int): Int =
        (b[i].toInt() and 0xff) or ((b[i + 1].toInt() and 0xff) shl 8) or
            ((b[i + 2].toInt() and 0xff) shl 16) or ((b[i + 3].toInt() and 0xff) shl 24)
    private fun be32(b: ByteArray, i: Int): Int =
        ((b[i].toInt() and 0xff) shl 24) or ((b[i + 1].toInt() and 0xff) shl 16) or
            ((b[i + 2].toInt() and 0xff) shl 8) or (b[i + 3].toInt() and 0xff)
    private fun asciiz(b: ByteArray, off: Int, max: Int): String =
        String(b, off, minOf(max, b.size - off), Charsets.US_ASCII).trim { it <= ' ' || it == ' ' }
    private fun sleep(ms: Long) = try { Thread.sleep(ms) } catch (_: InterruptedException) {}
    private fun sleep(ms: Int) = sleep(ms.toLong())
}
