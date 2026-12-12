package com.kinectviewer.otg

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Bundle
import android.view.View
import android.widget.Button
import android.widget.ImageView
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import com.google.mlkit.vision.common.InputImage
import com.google.mlkit.vision.face.FaceDetection
import com.google.mlkit.vision.face.FaceDetectorOptions
import com.google.mlkit.vision.pose.PoseDetection
import com.google.mlkit.vision.pose.PoseLandmark
import com.google.mlkit.vision.pose.defaults.PoseDetectorOptions
import java.nio.ByteBuffer
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong

class MainActivity : AppCompatActivity() {

    companion object {
        private const val ACTION_USB_PERMISSION = "com.kinectviewer.otg.USB_PERMISSION"
        private const val KINECT_VID = 0x045E
        private val KINECT_CAMERA_PIDS = setOf(0x02AE, 0x02BF, 0x02C2)
        // Motor (0x02B0) sengaja diabaikan agar daya OTG hemat & tidak butuh izin interface tambahan

        init {
            System.loadLibrary("kinect_otg")
        }
    }

    private lateinit var usbManager: UsbManager
    private lateinit var depthView: ImageView
    private lateinit var irView: ImageView
    private lateinit var statusText: TextView
    private lateinit var initLogText: TextView
    private lateinit var initLogScroll: ScrollView
    private lateinit var initLogContainer: View
    private lateinit var btnDepth: Button
    private lateinit var btnIr: Button
    private lateinit var btnToggleLog: Button

    private val usbExecutor = Executors.newSingleThreadExecutor()
    private val sessionGen = AtomicLong(0)
    @Volatile
    private var usbConnection: UsbDeviceConnection? = null
    @Volatile
    private var claimedInterface: UsbInterface? = null
    @Volatile
    private var activeDeviceId: Int = -1
    @Volatile
    private var pollThread: Thread? = null
    private val isStreaming = AtomicBoolean(false)
    private val depthUiPending = AtomicBoolean(false)
    private val irUiPending = AtomicBoolean(false)
    private val isVisionBusy = AtomicBoolean(false)
    private var lastVisionMs = 0L
    @Volatile
    private var streamMode = 1 // 0 = Depth 11-bit, 1 = IR 8-bit (mode tunggal ringan)

    @Volatile
    private var activeAltSetting = 1
    @Volatile
    private var epDepthAddr = 0x82
    @Volatile
    private var epDepthPktSize = 1920
    @Volatile
    private var epIrAddr = 0x81
    @Volatile
    private var epIrPktSize = 1920
    @Volatile
    private var javaAltSelected = false
    @Volatile
    private var usbDescLog = ""
    @Volatile
    private var lastShownLog = ""

    private val depthBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val irBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val irOverlayBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val visionWorkBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val irOverlayCanvas = Canvas(irOverlayBitmap)
    private val visionWorkCanvas = Canvas(visionWorkBitmap)

    private val depthRgba = ByteBuffer.allocateDirect(640 * 480 * 4)
    private val irRgba = ByteBuffer.allocateDirect(640 * 480 * 4)
    private val statsOut = IntArray(12)

    private data class OverlaySnapshot(
        val bones: List<FloatArray> = emptyList(),
        val joints: List<FloatArray> = emptyList(),
        val faces: List<android.graphics.Rect> = emptyList()
    )

    @Volatile
    private var latestOverlay = OverlaySnapshot()

    private val faceDetector by lazy {
        FaceDetection.getClient(
            FaceDetectorOptions.Builder()
                .setPerformanceMode(FaceDetectorOptions.PERFORMANCE_MODE_FAST)
                .build()
        )
    }

    private val poseDetector by lazy {
        PoseDetection.getClient(
            PoseDetectorOptions.Builder()
                .setDetectorMode(PoseDetectorOptions.STREAM_MODE)
                .build()
        )
    }

    private val bonePaint = Paint().apply {
        color = Color.CYAN
        strokeWidth = 4f
        isAntiAlias = true
    }

    private val jointPaint = Paint().apply {
        color = Color.WHITE
        style = Paint.Style.FILL
        isAntiAlias = true
    }

    private val facePaint = Paint().apply {
        color = Color.rgb(245, 158, 11)
        style = Paint.Style.STROKE
        strokeWidth = 3f
        isAntiAlias = true
    }

    private external fun nativeStartKinect(
        fd: Int,
        mode: Int,
        altSetting: Int,
        epDepthAddr: Int,
        epDepthPktSize: Int,
        epIrAddr: Int,
        epIrPktSize: Int,
        javaAltSelected: Boolean
    ): Int
    private external fun nativePollFrames(
        depthOut: ByteBuffer,
        irOut: ByteBuffer,
        allowDepth: Boolean,
        allowIr: Boolean
    ): Int
    private external fun nativeGetStats(out: IntArray)
    private external fun nativeGetInitLog(): String
    private external fun nativeStopKinect()

    private val usbReceiver = object : BroadcastReceiver() {
        override fun onReceive(context: Context, intent: Intent) {
            if (intent.action == ACTION_USB_PERMISSION) {
                val granted = intent.getBooleanExtra(UsbManager.EXTRA_PERMISSION_GRANTED, false)
                val device: UsbDevice? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                    intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
                } else {
                    @Suppress("DEPRECATION")
                    intent.getParcelableExtra(UsbManager.EXTRA_DEVICE)
                }
                if (granted && device != null) {
                    openKinectDevice(device)
                } else {
                    statusText.text = "Izin USB OTG ditolak oleh pengguna"
                }
            } else if (intent.action == UsbManager.ACTION_USB_DEVICE_DETACHED) {
                val detached: UsbDevice? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
                    intent.getParcelableExtra(UsbManager.EXTRA_DEVICE, UsbDevice::class.java)
                } else {
                    @Suppress("DEPRECATION")
                    intent.getParcelableExtra(UsbManager.EXTRA_DEVICE)
                }
                // Abaikan event detach dari sub-perangkat lain (mis. motor 0x02b0 / audio 0x02ad)
                if (detached == null || activeDeviceId == -1 || detached.deviceId == activeDeviceId) {
                    stopStream(closeConnection = true)
                    statusText.text = "Sensor Kinect dilepas dari port USB OTG"
                }
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        usbManager = getSystemService(Context.USB_SERVICE) as UsbManager
        depthView = findViewById(R.id.depthImageView)
        irView = findViewById(R.id.irImageView)
        statusText = findViewById(R.id.statusText)
        initLogText = findViewById(R.id.initLogText)
        initLogScroll = findViewById(R.id.initLogScroll)
        initLogContainer = findViewById(R.id.initLogContainer)
        btnDepth = findViewById(R.id.btnModeDepth)
        btnIr = findViewById(R.id.btnModeIr)
        btnToggleLog = findViewById(R.id.btnToggleLog)

        depthView.setImageBitmap(depthBitmap)
        irView.setImageBitmap(irOverlayBitmap)

        findViewById<Button>(R.id.btnConnect).setOnClickListener { scanAndRequestKinect() }
        btnDepth.setOnClickListener { switchMode(0) }
        btnIr.setOnClickListener { switchMode(1) }
        btnToggleLog.setOnClickListener {
            initLogContainer.visibility = if (initLogContainer.visibility == View.VISIBLE) View.GONE else View.VISIBLE
        }
        findViewById<Button>(R.id.btnCopyLog).setOnClickListener {
            val cb = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
            cb.setPrimaryClip(ClipData.newPlainText("KinectOTGLog", initLogText.text))
            Toast.makeText(this, "Log USB & PS1080 disalin ke clipboard", Toast.LENGTH_SHORT).show()
        }

        updateViewVisibility()

        val filter = IntentFilter(ACTION_USB_PERMISSION).apply {
            addAction(UsbManager.ACTION_USB_DEVICE_DETACHED)
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.TIRAMISU) {
            registerReceiver(usbReceiver, filter, Context.RECEIVER_NOT_EXPORTED)
        } else {
            registerReceiver(usbReceiver, filter)
        }

        scanAndRequestKinect()
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        setIntent(intent)
        if (usbConnection == null) {
            scanAndRequestKinect()
        }
    }

    private fun switchMode(newMode: Int) {
        if (streamMode == newMode && isStreaming.get()) return
        streamMode = newMode
        updateViewVisibility()
        val conn = usbConnection
        if (conn == null) {
            scanAndRequestKinect()
            return
        }
        val gen = sessionGen.incrementAndGet()
        isStreaming.set(false)
        statusText.text = "Mengalihkan mode ke ${modeName(newMode)}..."
        usbExecutor.execute {
            stopStreamSync(closeConnection = false)
            if (sessionGen.get() == gen && usbConnection === conn) {
                startNativeSessionBg(conn, newMode, gen)
            }
        }
    }

    private fun modeName(mode: Int): String = if (mode == 0) "Depth 11-bit" else "IR 8-bit"

    private fun updateViewVisibility() {
        depthView.visibility = if (streamMode == 0) View.VISIBLE else View.GONE
        irView.visibility = if (streamMode == 1) View.VISIBLE else View.GONE
        btnDepth.alpha = if (streamMode == 0) 1.0f else 0.55f
        btnIr.alpha = if (streamMode == 1) 1.0f else 0.55f
    }

    private fun decodeIsoMaxPacketSize(rawMax: Int): Int {
        // USB 2.0 High-Bandwidth ISO wMaxPacketSize: bits 0..10 = base size, bits 11..12 = extra transactions
        val base = rawMax and 0x07FF
        val mult = ((rawMax and 0x1800) shr 11) + 1
        val decoded = base * mult
        // Android USB HAL sering memangkas bit multiplier sehingga mengembalikan 960; Kinect Alt 1 wajib >= 1920B
        return if (decoded < 1920) 1920 else decoded
    }

    private fun scanAndRequestKinect() {
        val kinect = usbManager.deviceList.values.firstOrNull {
            it.vendorId == KINECT_VID && it.productId in KINECT_CAMERA_PIDS
        }
        if (kinect == null) {
            statusText.text = "Kinect 360 tidak terdeteksi. Pastikan adaptor 12V & kabel OTG terpasang."
            return
        }

        if (usbManager.hasPermission(kinect)) {
            openKinectDevice(kinect)
        } else {
            val flags = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
                PendingIntent.FLAG_MUTABLE
            } else {
                0
            }
            val pi = PendingIntent.getBroadcast(this, 0, Intent(ACTION_USB_PERMISSION), flags)
            usbManager.requestPermission(kinect, pi)
            statusText.text = "Meminta izin akses USB OTG Android..."
        }
    }

    private fun openKinectDevice(device: UsbDevice) {
        val gen = sessionGen.incrementAndGet()
        isStreaming.set(false)
        statusText.text = "Menghubungkan & menginisialisasi PS1080..."

        usbExecutor.execute {
            stopStreamSync(closeConnection = true)
            if (sessionGen.get() != gen) return@execute

            val conn = usbManager.openDevice(device)
            if (conn == null) {
                runOnUiThread { statusText.text = "Gagal membuka USB file descriptor Kinect" }
                return@execute
            }

            val descSb = StringBuilder()
            descSb.append("BUS devs: ")
            for (d in usbManager.deviceList.values) {
                descSb.append("[0x${d.vendorId.toString(16)}:0x${d.productId.toString(16)} if=${d.interfaceCount}] ")
            }
            descSb.append("\nDEV VID=0x${device.vendorId.toString(16)} PID=0x${device.productId.toString(16)} ifCount=${device.interfaceCount}\n")
            // Klaim interface 0 saja (Kamera Depth & IR) — lewati motor 0x02b0
            var baseInterface: UsbInterface? = null
            var isoInterface: UsbInterface? = null
            for (i in 0 until device.interfaceCount) {
                val intf = device.getInterface(i)
                if (intf.id == 0) {
                    descSb.append("IF0 alt=${intf.alternateSetting} eps=${intf.endpointCount} ")
                    if (intf.alternateSetting == 0 && baseInterface == null) {
                        baseInterface = intf
                    }
                    var hasIsoIn = false
                    for (e in 0 until intf.endpointCount) {
                        val ep = intf.getEndpoint(e)
                        descSb.append("[ep=0x${ep.address.toString(16)} type=${ep.type} rawMax=${ep.maxPacketSize}] ")
                        if (ep.type == UsbConstants.USB_ENDPOINT_XFER_ISOC &&
                            ep.direction == UsbConstants.USB_DIR_IN &&
                            ep.maxPacketSize > 0
                        ) {
                            hasIsoIn = true
                        }
                    }
                    descSb.append("\n")
                    // Pilih alt > 0 jika ada; pada Kinect 360 Model 1414 hanya ada alt=0 yang sudah punya EP ISO!
                    if (hasIsoIn && (isoInterface == null || (isoInterface.alternateSetting == 0 && intf.alternateSetting > 0))) {
                        isoInterface = intf
                    }
                }
            }

            val claimTarget = baseInterface ?: isoInterface ?: device.getInterface(0)
            if (!conn.claimInterface(claimTarget, true)) {
                conn.close()
                runOnUiThread {
                    statusText.text = "Gagal klaim Interface 0 kamera Kinect"
                    initLogText.text = descSb.toString() + "ERR: claimInterface(0) == false"
                }
                return@execute
            }

            activeAltSetting = isoInterface?.alternateSetting ?: 0
            epIrAddr = 0x81
            epIrPktSize = 1920
            epDepthAddr = 0x82
            epDepthPktSize = 1920

            if (isoInterface != null) {
                for (e in 0 until isoInterface.endpointCount) {
                    val ep = isoInterface.getEndpoint(e)
                    if (ep.direction == UsbConstants.USB_DIR_IN && ep.maxPacketSize > 0) {
                        val decodedPkt = decodeIsoMaxPacketSize(ep.maxPacketSize)
                        if (ep.endpointNumber == 1) {
                            epIrAddr = ep.address
                            epIrPktSize = decodedPkt
                        } else if (ep.endpointNumber == 2) {
                            epDepthAddr = ep.address
                            epDepthPktSize = decodedPkt
                        }
                    }
                }
                javaAltSelected = if (activeAltSetting > 0) {
                    conn.setInterface(isoInterface)
                } else {
                    // Alt 0 sudah aktif otomatis oleh claimInterface; jangan kirim SET_INTERFACE(0,1) yg tidak ada
                    true
                }
            } else {
                javaAltSelected = false
            }

            descSb.append("Alt=$activeAltSetting javaAlt=$javaAltSelected EP_IR=0x${epIrAddr.toString(16)}($epIrPktSize B) EP_D=0x${epDepthAddr.toString(16)}($epDepthPktSize B)")
            usbDescLog = descSb.toString()

            if (sessionGen.get() != gen) {
                conn.close()
                return@execute
            }

            usbConnection = conn
            claimedInterface = claimTarget
            activeDeviceId = device.deviceId
            startNativeSessionBg(conn, streamMode, gen)
        }
    }

    private fun refreshInitLogUi() {
        val nativeLog = nativeGetInitLog()
        val combined = if (usbDescLog.isNotEmpty()) "$usbDescLog\n$nativeLog" else nativeLog
        if (combined != lastShownLog) {
            lastShownLog = combined
            initLogText.text = combined
            initLogScroll.post { initLogScroll.fullScroll(View.FOCUS_DOWN) }
        }
    }

    private fun startNativeSessionBg(conn: UsbDeviceConnection, mode: Int, gen: Long) {
        val rc = nativeStartKinect(
            conn.fileDescriptor,
            mode,
            activeAltSetting,
            epDepthAddr,
            epDepthPktSize,
            epIrAddr,
            epIrPktSize,
            javaAltSelected
        )
        if (sessionGen.get() != gen) {
            nativeStopKinect()
            return
        }
        if (rc != 0) {
            runOnUiThread {
                statusText.text = "Inisialisasi PS1080 gagal (kode $rc)"
                refreshInitLogUi()
            }
            return
        }

        depthUiPending.set(false)
        irUiPending.set(false)
        latestOverlay = OverlaySnapshot()
        isStreaming.set(true)

        val modeLabel = modeName(mode)
        runOnUiThread {
            statusText.text = "Streaming Aktif · $modeLabel · Alt=$activeAltSetting(${if (javaAltSelected) "OK" else "IOCTL"})"
            refreshInitLogUi()
        }

        pollThread = Thread {
            var lastStatTime = System.currentTimeMillis()
            while (isStreaming.get() && sessionGen.get() == gen) {
                val allowDepth = !depthUiPending.get()
                val allowIr = !irUiPending.get()
                val updated = nativePollFrames(depthRgba, irRgba, allowDepth, allowIr)

                if ((updated and 1) != 0) {
                    depthUiPending.set(true)
                    runOnUiThread {
                        try {
                            depthRgba.rewind()
                            depthBitmap.copyPixelsFromBuffer(depthRgba)
                            depthView.invalidate()
                        } finally {
                            depthUiPending.set(false)
                        }
                    }
                }

                if ((updated and 2) != 0) {
                    irUiPending.set(true)
                    runOnUiThread {
                        try {
                            irRgba.rewind()
                            irBitmap.copyPixelsFromBuffer(irRgba)
                            renderIrWithCachedOverlay()
                            val nowVision = System.currentTimeMillis()
                            if (nowVision - lastVisionMs >= 110L) {
                                lastVisionMs = nowVision
                                triggerAsyncVision()
                            }
                        } finally {
                            irUiPending.set(false)
                        }
                    }
                }

                val now = System.currentTimeMillis()
                if (now - lastStatTime >= 1000) {
                    lastStatTime = now
                    nativeGetStats(statsOut)
                    val dFps = statsOut[0]
                    val iFps = statsOut[1]
                    val dPkt = statsOut[2]
                    val iPkt = statsOut[3]
                    val dropFrames = statsOut[4]
                    val isoErr = statsOut[5]
                    val lastFlag = statsOut[6]
                    val activeUrbs = statsOut[7]
                    val regErr = statsOut[8]
                    val lastLen = statsOut[9]
                    val recCount = statsOut[10]
                    val verifiedAlt = statsOut[11]
                    runOnUiThread {
                        if (isStreaming.get() && sessionGen.get() == gen) {
                            statusText.text = "$modeLabel · Alt:${verifiedAlt} · D:${dFps}fps(${dPkt}p) IR:${iFps}fps(${iPkt}p) · ${lastLen}B Drop:${dropFrames} Err:${isoErr} Reg:${regErr} Rec:${recCount} URB:${activeUrbs} Fl:${lastFlag.toString(16)}"
                            refreshInitLogUi()
                        }
                    }
                }

                if (updated == 0) {
                    Thread.sleep(2)
                }
            }
        }.apply { start() }
    }

    private fun renderIrWithCachedOverlay() {
        irOverlayCanvas.drawBitmap(irBitmap, 0f, 0f, null)
        val snap = latestOverlay
        for (seg in snap.bones) {
            irOverlayCanvas.drawLine(seg[0], seg[1], seg[2], seg[3], bonePaint)
        }
        for (pt in snap.joints) {
            irOverlayCanvas.drawCircle(pt[0], pt[1], 4.5f, jointPaint)
        }
        for (rect in snap.faces) {
            irOverlayCanvas.drawRect(rect, facePaint)
        }
        irView.invalidate()
    }

    private fun triggerAsyncVision() {
        if (!isVisionBusy.compareAndSet(false, true)) return
        visionWorkCanvas.drawBitmap(irBitmap, 0f, 0f, null)
        val image = InputImage.fromBitmap(visionWorkBitmap, 0)
        poseDetector.process(image).addOnSuccessListener { pose ->
            faceDetector.process(image).addOnSuccessListener { faces ->
                val pairs = listOf(
                    PoseLandmark.LEFT_SHOULDER to PoseLandmark.RIGHT_SHOULDER,
                    PoseLandmark.LEFT_SHOULDER to PoseLandmark.LEFT_ELBOW,
                    PoseLandmark.LEFT_ELBOW to PoseLandmark.LEFT_WRIST,
                    PoseLandmark.RIGHT_SHOULDER to PoseLandmark.RIGHT_ELBOW,
                    PoseLandmark.RIGHT_ELBOW to PoseLandmark.RIGHT_WRIST,
                    PoseLandmark.LEFT_SHOULDER to PoseLandmark.LEFT_HIP,
                    PoseLandmark.RIGHT_SHOULDER to PoseLandmark.RIGHT_HIP,
                    PoseLandmark.LEFT_HIP to PoseLandmark.RIGHT_HIP,
                    PoseLandmark.LEFT_HIP to PoseLandmark.LEFT_KNEE,
                    PoseLandmark.LEFT_KNEE to PoseLandmark.LEFT_ANKLE,
                    PoseLandmark.RIGHT_HIP to PoseLandmark.RIGHT_KNEE,
                    PoseLandmark.RIGHT_KNEE to PoseLandmark.RIGHT_ANKLE
                )
                val bones = ArrayList<FloatArray>(pairs.size)
                for ((aType, bType) in pairs) {
                    val a = pose.getPoseLandmark(aType)
                    val b = pose.getPoseLandmark(bType)
                    if (a != null && b != null) {
                        bones.add(floatArrayOf(a.position.x, a.position.y, b.position.x, b.position.y))
                    }
                }
                val joints = pose.allPoseLandmarks.map { floatArrayOf(it.position.x, it.position.y) }
                val faceRects = faces.map { it.boundingBox }
                latestOverlay = OverlaySnapshot(bones, joints, faceRects)
            }.addOnCompleteListener {
                isVisionBusy.set(false)
            }
        }.addOnFailureListener {
            isVisionBusy.set(false)
        }
    }

    private fun stopStreamSync(closeConnection: Boolean) {
        isStreaming.set(false)
        try {
            pollThread?.join(500)
        } catch (_: InterruptedException) {
        }
        pollThread = null
        nativeStopKinect()
        if (closeConnection) {
            try {
                claimedInterface?.let { usbConnection?.releaseInterface(it) }
            } catch (_: Exception) {
            }
            claimedInterface = null
            activeDeviceId = -1
            usbConnection?.close()
            usbConnection = null
        }
    }

    private fun stopStream(closeConnection: Boolean = true) {
        sessionGen.incrementAndGet()
        isStreaming.set(false)
        usbExecutor.execute {
            stopStreamSync(closeConnection)
        }
    }

    override fun onDestroy() {
        super.onDestroy()
        sessionGen.incrementAndGet()
        isStreaming.set(false)
        usbExecutor.execute { stopStreamSync(closeConnection = true) }
        usbExecutor.shutdown()
        try {
            usbExecutor.awaitTermination(2000, TimeUnit.MILLISECONDS)
        } catch (_: InterruptedException) {
        }
        unregisterReceiver(usbReceiver)
    }
}
