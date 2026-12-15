package com.kinectviewer.otg

import android.Manifest
import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.ClipData
import android.content.ClipboardManager
import android.content.ContentValues
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.ImageFormat
import android.graphics.Matrix
import android.graphics.Paint
import android.hardware.camera2.CameraCaptureSession
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraDevice
import android.hardware.camera2.CameraManager
import android.hardware.camera2.CaptureRequest
import android.hardware.usb.UsbConstants
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbInterface
import android.hardware.usb.UsbManager
import android.media.Image
import android.media.ImageReader
import android.os.Build
import android.os.Bundle
import android.os.Environment
import android.os.Handler
import android.os.HandlerThread
import android.provider.MediaStore
import android.view.Surface
import android.view.View
import android.widget.Button
import android.widget.ImageView
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import androidx.core.content.FileProvider
import com.google.mlkit.vision.common.InputImage
import com.google.mlkit.vision.face.FaceDetection
import com.google.mlkit.vision.face.FaceDetectorOptions
import com.google.mlkit.vision.pose.Pose
import com.google.mlkit.vision.pose.PoseDetection
import com.google.mlkit.vision.pose.PoseLandmark
import com.google.mlkit.vision.pose.defaults.PoseDetectorOptions
import java.io.File
import java.nio.ByteBuffer
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong

class MainActivity : AppCompatActivity() {

    companion object {
        private const val ACTION_USB_PERMISSION = "com.kinectviewer.otg.USB_PERMISSION"
        private const val CAMERA_PERMISSION_CODE = 1001
        private const val MAX_MOCAP_FRAMES = 5400
        private const val KINECT_VID = 0x045E
        private val KINECT_CAMERA_PIDS = setOf(0x02AE, 0x02BF, 0x02C2)
        private const val VISION_W = 320
        private const val VISION_H = 240
        private const val VISION_SCALE = 2f
        // Motor (0x02B0) sengaja diabaikan agar daya OTG hemat & tidak butuh izin interface tambahan

        init {
            System.loadLibrary("kinect_otg")
        }
    }

    private lateinit var usbManager: UsbManager
    private lateinit var cameraManager: CameraManager
    private lateinit var depthView: ImageView
    private lateinit var frontCamView: ImageView
    private lateinit var statusText: TextView
    private lateinit var mocapStatusText: TextView
    private lateinit var mocapRecBadge: TextView
    private lateinit var initLogText: TextView
    private lateinit var initLogScroll: ScrollView
    private lateinit var initLogContainer: View
    private lateinit var btnDepth: Button
    private lateinit var btnFrontCam: Button
    private lateinit var btnRecordMocap: Button
    private lateinit var btnSaveMocap: Button
    private lateinit var btnCopyMocap: Button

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
    private val frontUiPending = AtomicBoolean(false)
    private val isVisionBusy = AtomicBoolean(false)
    private val isFaceBusy = AtomicBoolean(false)
    private var lastVisionMs = 0L
    private var lastFaceMs = 0L
    private var lastMocapUiMs = 0L
    private var lastShownJointCount = -1
    @Volatile
    private var streamMode = 0 // 0 = Depth 11-bit (Kinect Laser), 1 = Kamera Internal Depan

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

    private val frontCamActive = AtomicBoolean(false)
    private var frontCamThread: HandlerThread? = null
    private var frontCamHandler: Handler? = null
    private var cameraDevice: CameraDevice? = null
    private var cameraSession: CameraCaptureSession? = null
    private var imageReader: ImageReader? = null
    private var frontSensorOrientation = 270
    private var frontCamW = 640
    private var frontCamH = 480
    private var frontYuvPixels = IntArray(640 * 480)
    private var frontRawBitmap: Bitmap? = null
    private var frontFpsFrames = 0
    private var frontFpsWindowMs = 0L
    private var frontFpsValue = 0

    private val depthBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val depthOverlayBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val frontCleanBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val frontOverlayBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val visionWorkBitmap = Bitmap.createBitmap(VISION_W, VISION_H, Bitmap.Config.ARGB_8888)
    private val faceWorkBitmap = Bitmap.createBitmap(VISION_W, VISION_H, Bitmap.Config.ARGB_8888)
    private val visionWorkDstRect = android.graphics.Rect(0, 0, VISION_W, VISION_H)
    private val visionScalePaint = Paint().apply { isFilterBitmap = true }
    private val depthOverlayCanvas = Canvas(depthOverlayBitmap)
    private val frontCleanCanvas = Canvas(frontCleanBitmap)
    private val frontOverlayCanvas = Canvas(frontOverlayBitmap)
    private val visionWorkCanvas = Canvas(visionWorkBitmap)
    private val faceWorkCanvas = Canvas(faceWorkBitmap)

    private val depthRgba = ByteBuffer.allocateDirect(640 * 480 * 4)
    private val statsOut = IntArray(12)

    private data class OverlaySnapshot(
        val bones: List<FloatArray> = emptyList(),
        val joints: List<FloatArray> = emptyList(),
        val faces: List<android.graphics.Rect> = emptyList()
    )

    private data class MocapJoint(
        val id: Int,
        val name: String,
        val x: Float,
        val y: Float,
        val z: Float,
        val vis: Float
    )

    private data class MocapFrame(
        val tMs: Long,
        val mode: String,
        val joints: List<MocapJoint>
    )

    private val isRecordingMocap = AtomicBoolean(false)
    private val mocapLock = Any()
    private val mocapFrames = ArrayList<MocapFrame>()
    @Volatile
    private var mocapStartMs = 0L

    @Volatile
    private var latestOverlay = OverlaySnapshot()
    @Volatile
    private var latestFaces: List<android.graphics.Rect> = emptyList()

    private val faceDetector by lazy {
        FaceDetection.getClient(
            FaceDetectorOptions.Builder()
                .setPerformanceMode(FaceDetectorOptions.PERFORMANCE_MODE_FAST)
                .setMinFaceSize(0.18f)
                .build()
        )
    }

    private val poseDetector by lazy {
        PoseDetection.getClient(
            PoseDetectorOptions.Builder()
                .setDetectorMode(PoseDetectorOptions.STREAM_MODE)
                .setPreferredHardwareConfigs(PoseDetectorOptions.CPU_GPU)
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
    private external fun nativePollDepth(depthOut: ByteBuffer, allowDepth: Boolean): Int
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
                    if (streamMode == 0) {
                        openKinectDevice(device)
                    }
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
                    if (streamMode == 0) {
                        statusText.text = "Sensor Kinect dilepas dari port USB OTG"
                    }
                }
            }
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        usbManager = getSystemService(Context.USB_SERVICE) as UsbManager
        cameraManager = getSystemService(Context.CAMERA_SERVICE) as CameraManager
        depthView = findViewById(R.id.depthImageView)
        frontCamView = findViewById(R.id.frontCamImageView)
        statusText = findViewById(R.id.statusText)
        mocapStatusText = findViewById(R.id.mocapStatusText)
        mocapRecBadge = findViewById(R.id.mocapRecBadge)
        initLogText = findViewById(R.id.initLogText)
        initLogScroll = findViewById(R.id.initLogScroll)
        initLogContainer = findViewById(R.id.initLogContainer)
        btnDepth = findViewById(R.id.btnModeDepth)
        btnFrontCam = findViewById(R.id.btnModeFrontCam)
        btnRecordMocap = findViewById(R.id.btnRecordMocap)
        btnSaveMocap = findViewById(R.id.btnSaveMocap)
        btnCopyMocap = findViewById(R.id.btnCopyMocap)

        depthView.setImageBitmap(depthOverlayBitmap)
        frontCamView.setImageBitmap(frontOverlayBitmap)

        findViewById<Button>(R.id.btnConnect).setOnClickListener {
            if (streamMode != 0) {
                streamMode = 0
                stopFrontCamera()
                updateViewVisibility()
            }
            scanAndRequestKinect()
        }
        btnDepth.setOnClickListener { switchMode(0) }
        btnFrontCam.setOnClickListener { switchMode(1) }
        btnRecordMocap.setOnClickListener { toggleMocapRecording() }
        btnSaveMocap.setOnClickListener { saveAndShareMocap() }
        btnCopyMocap.setOnClickListener { copyMocapJson() }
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

        if (streamMode == 0) {
            scanAndRequestKinect()
        } else {
            startFrontCameraWithPermission()
        }
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        setIntent(intent)
        if (streamMode == 0 && usbConnection == null) {
            scanAndRequestKinect()
        }
    }

    override fun onPause() {
        super.onPause()
        if (streamMode == 1) {
            stopFrontCamera()
        }
    }

    override fun onResume() {
        super.onResume()
        if (streamMode == 1 && !frontCamActive.get() &&
            ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED
        ) {
            startFrontCamera()
        }
    }

    override fun onRequestPermissionsResult(
        requestCode: Int,
        permissions: Array<out String>,
        grantResults: IntArray
    ) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == CAMERA_PERMISSION_CODE) {
            if (grantResults.isNotEmpty() && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
                if (streamMode == 1) startFrontCamera()
            } else {
                statusText.text = "Izin kamera internal depan ditolak"
            }
        }
    }

    private fun switchMode(newMode: Int) {
        if (newMode == 0 && streamMode == 0 && isStreaming.get()) return
        if (newMode == 1 && streamMode == 1 && frontCamActive.get()) return

        streamMode = newMode
        updateViewVisibility()

        if (newMode == 1) {
            stopStream(closeConnection = false)
            startFrontCameraWithPermission()
            return
        }

        stopFrontCamera()
        val conn = usbConnection
        if (conn == null) {
            scanAndRequestKinect()
            return
        }
        val gen = sessionGen.incrementAndGet()
        isStreaming.set(false)
        statusText.text = "Mengalihkan ke Depth 11-bit (Kinect Laser)..."
        usbExecutor.execute {
            stopStreamSync(closeConnection = false)
            if (sessionGen.get() == gen && usbConnection === conn && streamMode == 0) {
                startNativeSessionBg(conn, 0, gen)
            }
        }
    }

    private fun modeName(mode: Int): String = if (mode == 0) "Depth 11-bit" else "Kamera Depan"

    private fun updateViewVisibility() {
        depthView.visibility = if (streamMode == 0) View.VISIBLE else View.GONE
        frontCamView.visibility = if (streamMode == 1) View.VISIBLE else View.GONE
        btnDepth.alpha = if (streamMode == 0) 1.0f else 0.55f
        btnFrontCam.alpha = if (streamMode == 1) 1.0f else 0.55f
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
                        descSb.append("[ep=0x${ep.address.toString(16)} type=${ep.type} rawMax=${ep.maxPacketSize} int=${ep.interval}] ")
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
                    // Alt 0 pada 0x02ae sudah aktif dari claimInterface; memanggil setInterface(0,0) justru menghentikan stream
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
                statusText.text = when (rc) {
                    -110 -> "PS1080 tidak merespons (ETIMEDOUT 110): cabut adaptor 12V & OTG 5 detik lalu pasang lagi"
                    -19, -9 -> "Koneksi USB OTG terputus (ENODEV): periksa kabel OTG / pakai Hub OTG berdaya"
                    else -> "Inisialisasi PS1080 gagal (kode $rc)"
                }
                refreshInitLogUi()
            }
            return
        }

        depthUiPending.set(false)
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
                val updated = nativePollDepth(depthRgba, allowDepth)

                if ((updated and 1) != 0) {
                    depthUiPending.set(true)
                    runOnUiThread {
                        try {
                            depthRgba.rewind()
                            depthBitmap.copyPixelsFromBuffer(depthRgba)
                            renderDepthWithCachedOverlay()
                            val nowVision = System.currentTimeMillis()
                            if (nowVision - lastVisionMs >= 33L) {
                                lastVisionMs = nowVision
                                triggerAsyncVision(depthBitmap, skipFace = true)
                            }
                        } finally {
                            depthUiPending.set(false)
                        }
                    }
                }

                val now = System.currentTimeMillis()
                if (now - lastStatTime >= 1000) {
                    lastStatTime = now
                    nativeGetStats(statsOut)
                    val dFps = statsOut[0]
                    val dPkt = statsOut[2]
                    val dropFrames = statsOut[4]
                    val isoErr = statsOut[5]
                    val lastFlag = statsOut[6]
                    val activeUrbs = statsOut[7]
                    val regErr = statsOut[8]
                    val lastLen = statsOut[9]
                    val recCount = statsOut[10]
                    val verifiedAlt = statsOut[11]
                    runOnUiThread {
                        if (isStreaming.get() && sessionGen.get() == gen && streamMode == 0) {
                            statusText.text = "Depth · Alt:${verifiedAlt} · ${dFps}fps(${dPkt}p) · ${lastLen}B Drop:${dropFrames} Err:${isoErr} Reg:${regErr} Rec:${recCount} URB:${activeUrbs} Fl:${lastFlag.toString(16)}"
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

    private fun startFrontCameraWithPermission() {
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) {
            startFrontCamera()
        } else {
            statusText.text = "Meminta izin kamera internal depan..."
            ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.CAMERA), CAMERA_PERMISSION_CODE)
        }
    }

    private fun startFrontCamera() {
        if (frontCamActive.get()) return
        stopFrontCamera()

        try {
            var chosenId: String? = null
            for (id in cameraManager.cameraIdList) {
                val chars = cameraManager.getCameraCharacteristics(id)
                if (chars.get(CameraCharacteristics.LENS_FACING) == CameraCharacteristics.LENS_FACING_FRONT) {
                    chosenId = id
                    break
                }
            }
            if (chosenId == null) {
                chosenId = cameraManager.cameraIdList.firstOrNull()
            }
            if (chosenId == null) {
                statusText.text = "Kamera internal depan tidak ditemukan pada perangkat ini"
                return
            }

            val chars = cameraManager.getCameraCharacteristics(chosenId)
            frontSensorOrientation = chars.get(CameraCharacteristics.SENSOR_ORIENTATION) ?: 270
            val map = chars.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)
            val sizes = map?.getOutputSizes(ImageFormat.YUV_420_888) ?: emptyArray()
            val bestSize = sizes.minByOrNull { s ->
                val targetDiff = kotlin.math.abs(s.width - 640) + kotlin.math.abs(s.height - 480)
                if (s.width >= 320 && s.height >= 240) targetDiff else targetDiff + 10000
            }
            frontCamW = bestSize?.width ?: 640
            frontCamH = bestSize?.height ?: 480
            if (frontYuvPixels.size != frontCamW * frontCamH) {
                frontYuvPixels = IntArray(frontCamW * frontCamH)
            }
            frontRawBitmap = Bitmap.createBitmap(frontCamW, frontCamH, Bitmap.Config.ARGB_8888)
            frontFpsFrames = 0
            frontFpsWindowMs = System.currentTimeMillis()
            frontFpsValue = 0
            latestOverlay = OverlaySnapshot()

            val thread = HandlerThread("FrontCamThread").apply { start() }
            frontCamThread = thread
            val handler = Handler(thread.looper)
            frontCamHandler = handler

            val reader = ImageReader.newInstance(frontCamW, frontCamH, ImageFormat.YUV_420_888, 2)
            imageReader = reader
            reader.setOnImageAvailableListener({ r ->
                val img = try { r.acquireLatestImage() } catch (_: Exception) { null } ?: return@setOnImageAvailableListener
                try {
                    if (!frontCamActive.get() || streamMode != 1) return@setOnImageAvailableListener
                    processFrontImage(img)
                } finally {
                    img.close()
                }
            }, handler)

            frontCamActive.set(true)
            statusText.text = "Membuka Kamera Depan (${frontCamW}x${frontCamH})..."

            cameraManager.openCamera(chosenId, object : CameraDevice.StateCallback() {
                override fun onOpened(camera: CameraDevice) {
                    if (!frontCamActive.get() || streamMode != 1) {
                        camera.close()
                        return
                    }
                    cameraDevice = camera
                    try {
                        val surface = reader.surface
                        val reqBuilder = camera.createCaptureRequest(CameraDevice.TEMPLATE_PREVIEW).apply {
                            addTarget(surface)
                            set(CaptureRequest.CONTROL_MODE, CaptureRequest.CONTROL_MODE_AUTO)
                        }
                        @Suppress("DEPRECATION")
                        camera.createCaptureSession(listOf(surface), object : CameraCaptureSession.StateCallback() {
                            override fun onConfigured(session: CameraCaptureSession) {
                                if (!frontCamActive.get() || streamMode != 1) {
                                    session.close()
                                    return
                                }
                                cameraSession = session
                                try {
                                    session.setRepeatingRequest(reqBuilder.build(), null, handler)
                                    runOnUiThread {
                                        if (streamMode == 1 && frontCamActive.get()) {
                                            statusText.text = "Kamera Depan Aktif · ${frontCamW}x${frontCamH}"
                                        }
                                    }
                                } catch (e: Exception) {
                                    runOnUiThread { statusText.text = "Gagal memulai stream kamera depan: ${e.message}" }
                                }
                            }

                            override fun onConfigureFailed(session: CameraCaptureSession) {
                                runOnUiThread { statusText.text = "Konfigurasi sesi Kamera Depan gagal" }
                            }
                        }, handler)
                    } catch (e: Exception) {
                        runOnUiThread { statusText.text = "Gagal membuat capture kamera depan: ${e.message}" }
                    }
                }

                override fun onDisconnected(camera: CameraDevice) {
                    camera.close()
                    if (cameraDevice === camera) cameraDevice = null
                    frontCamActive.set(false)
                }

                override fun onError(camera: CameraDevice, error: Int) {
                    camera.close()
                    if (cameraDevice === camera) cameraDevice = null
                    frontCamActive.set(false)
                    runOnUiThread { statusText.text = "Kamera Depan error (kode $error)" }
                }
            }, handler)
        } catch (se: SecurityException) {
            frontCamActive.set(false)
            statusText.text = "Izin kamera depan diperlukan"
        } catch (e: Exception) {
            frontCamActive.set(false)
            statusText.text = "Gagal membuka Kamera Depan: ${e.message}"
        }
    }

    private fun stopFrontCamera() {
        frontCamActive.set(false)
        try {
            cameraSession?.close()
        } catch (_: Exception) {
        }
        cameraSession = null
        try {
            cameraDevice?.close()
        } catch (_: Exception) {
        }
        cameraDevice = null
        try {
            imageReader?.close()
        } catch (_: Exception) {
        }
        imageReader = null
        frontCamThread?.quitSafely()
        try {
            frontCamThread?.join(400)
        } catch (_: InterruptedException) {
        }
        frontCamThread = null
        frontCamHandler = null
    }

    private fun yuv420ToArgb(image: Image, outPixels: IntArray) {
        val w = image.width
        val h = image.height
        val yPlane = image.planes[0]
        val uPlane = image.planes[1]
        val vPlane = image.planes[2]

        val yBuf = yPlane.buffer
        val uBuf = uPlane.buffer
        val vBuf = vPlane.buffer

        val yRowStride = yPlane.rowStride
        val yPixelStride = yPlane.pixelStride
        val uRowStride = uPlane.rowStride
        val uPixelStride = uPlane.pixelStride
        val vRowStride = vPlane.rowStride
        val vPixelStride = vPlane.pixelStride

        var idx = 0
        for (y in 0 until h) {
            val yRow = y * yRowStride
            val uvRowU = (y shr 1) * uRowStride
            val uvRowV = (y shr 1) * vRowStride
            for (x in 0 until w) {
                val yVal = (yBuf.get(yRow + x * yPixelStride).toInt() and 0xFF) - 16
                val uvCol = x shr 1
                val uVal = (uBuf.get(uvRowU + uvCol * uPixelStride).toInt() and 0xFF) - 128
                val vVal = (vBuf.get(uvRowV + uvCol * vPixelStride).toInt() and 0xFF) - 128

                val y1192 = if (yVal < 0) 0 else 1192 * yVal
                var r = (y1192 + 1634 * vVal) shr 10
                var g = (y1192 - 833 * vVal - 400 * uVal) shr 10
                var b = (y1192 + 2066 * uVal) shr 10

                if (r < 0) r = 0 else if (r > 255) r = 255
                if (g < 0) g = 0 else if (g > 255) g = 255
                if (b < 0) b = 0 else if (b > 255) b = 255

                outPixels[idx++] = 0xFF000000.toInt() or (r shl 16) or (g shl 8) or b
            }
        }
    }

    private fun processFrontImage(image: Image) {
        val rawBmp = frontRawBitmap ?: return
        if (image.width != frontCamW || image.height != frontCamH) return
        yuv420ToArgb(image, frontYuvPixels)
        rawBmp.setPixels(frontYuvPixels, 0, frontCamW, 0, 0, frontCamW, frontCamH)

        frontFpsFrames++
        val nowMs = System.currentTimeMillis()
        if (nowMs - frontFpsWindowMs >= 1000L) {
            frontFpsValue = frontFpsFrames
            frontFpsFrames = 0
            frontFpsWindowMs = nowMs
            val snap = latestOverlay
            runOnUiThread {
                if (streamMode == 1 && frontCamActive.get()) {
                    statusText.text = "Kamera Depan · ${frontFpsValue}fps · ${frontCamW}x${frontCamH} · Wajah:${snap.faces.size} Sendi:${snap.joints.size}"
                }
            }
        }

        if (!frontUiPending.compareAndSet(false, true)) return

        @Suppress("DEPRECATION")
        val displayRot = windowManager.defaultDisplay.rotation
        val displayDeg = when (displayRot) {
            Surface.ROTATION_0 -> 0
            Surface.ROTATION_90 -> 90
            Surface.ROTATION_180 -> 180
            Surface.ROTATION_270 -> 270
            else -> 0
        }
        val rotateDeg = (frontSensorOrientation + displayDeg) % 360
        val rotW = if (rotateDeg == 90 || rotateDeg == 270) frontCamH.toFloat() else frontCamW.toFloat()
        val rotH = if (rotateDeg == 90 || rotateDeg == 270) frontCamW.toFloat() else frontCamH.toFloat()
        val scale = minOf(640f / rotW, 480f / rotH)

        val matrix = Matrix()
        matrix.postTranslate(-frontCamW / 2f, -frontCamH / 2f)
        matrix.postRotate(rotateDeg.toFloat())
        matrix.postScale(-scale, scale)
        matrix.postTranslate(320f, 240f)

        runOnUiThread {
            try {
                if (streamMode == 1 && frontCamActive.get()) {
                    frontCleanCanvas.drawColor(Color.rgb(14, 19, 29))
                    frontCleanCanvas.drawBitmap(rawBmp, matrix, null)
                    renderFrontWithCachedOverlay()
                    val nowVision = System.currentTimeMillis()
                    if (nowVision - lastVisionMs >= 33L) {
                        lastVisionMs = nowVision
                        triggerAsyncVision(frontCleanBitmap, skipFace = false)
                    }
                    if (nowVision - lastFaceMs >= 160L) {
                        lastFaceMs = nowVision
                        triggerAsyncFace(frontCleanBitmap)
                    }
                }
            } finally {
                frontUiPending.set(false)
            }
        }
    }

    private fun drawOverlayOnCanvas(canvas: Canvas, snap: OverlaySnapshot) {
        for (seg in snap.bones) {
            canvas.drawLine(seg[0], seg[1], seg[2], seg[3], bonePaint)
        }
        for (pt in snap.joints) {
            canvas.drawCircle(pt[0], pt[1], 4.5f, jointPaint)
        }
        for (rect in snap.faces) {
            canvas.drawRect(rect, facePaint)
        }
    }

    private fun renderDepthWithCachedOverlay() {
        depthOverlayCanvas.drawBitmap(depthBitmap, 0f, 0f, null)
        drawOverlayOnCanvas(depthOverlayCanvas, latestOverlay)
        depthView.invalidate()
    }

    private fun renderFrontWithCachedOverlay() {
        frontOverlayCanvas.drawBitmap(frontCleanBitmap, 0f, 0f, null)
        drawOverlayOnCanvas(frontOverlayCanvas, latestOverlay)
        frontCamView.invalidate()
    }

    private fun landmarkName(id: Int): String = when (id) {
        PoseLandmark.NOSE -> "NOSE"
        PoseLandmark.LEFT_EYE_INNER -> "LEFT_EYE_INNER"
        PoseLandmark.LEFT_EYE -> "LEFT_EYE"
        PoseLandmark.LEFT_EYE_OUTER -> "LEFT_EYE_OUTER"
        PoseLandmark.RIGHT_EYE_INNER -> "RIGHT_EYE_INNER"
        PoseLandmark.RIGHT_EYE -> "RIGHT_EYE"
        PoseLandmark.RIGHT_EYE_OUTER -> "RIGHT_EYE_OUTER"
        PoseLandmark.LEFT_EAR -> "LEFT_EAR"
        PoseLandmark.RIGHT_EAR -> "RIGHT_EAR"
        PoseLandmark.LEFT_MOUTH -> "LEFT_MOUTH"
        PoseLandmark.RIGHT_MOUTH -> "RIGHT_MOUTH"
        PoseLandmark.LEFT_SHOULDER -> "LEFT_SHOULDER"
        PoseLandmark.RIGHT_SHOULDER -> "RIGHT_SHOULDER"
        PoseLandmark.LEFT_ELBOW -> "LEFT_ELBOW"
        PoseLandmark.RIGHT_ELBOW -> "RIGHT_ELBOW"
        PoseLandmark.LEFT_WRIST -> "LEFT_WRIST"
        PoseLandmark.RIGHT_WRIST -> "RIGHT_WRIST"
        PoseLandmark.LEFT_PINKY -> "LEFT_PINKY"
        PoseLandmark.RIGHT_PINKY -> "RIGHT_PINKY"
        PoseLandmark.LEFT_INDEX -> "LEFT_INDEX"
        PoseLandmark.RIGHT_INDEX -> "RIGHT_INDEX"
        PoseLandmark.LEFT_THUMB -> "LEFT_THUMB"
        PoseLandmark.RIGHT_THUMB -> "RIGHT_THUMB"
        PoseLandmark.LEFT_HIP -> "LEFT_HIP"
        PoseLandmark.RIGHT_HIP -> "RIGHT_HIP"
        PoseLandmark.LEFT_KNEE -> "LEFT_KNEE"
        PoseLandmark.RIGHT_KNEE -> "RIGHT_KNEE"
        PoseLandmark.LEFT_ANKLE -> "LEFT_ANKLE"
        PoseLandmark.RIGHT_ANKLE -> "RIGHT_ANKLE"
        PoseLandmark.LEFT_HEEL -> "LEFT_HEEL"
        PoseLandmark.RIGHT_HEEL -> "RIGHT_HEEL"
        PoseLandmark.LEFT_FOOT_INDEX -> "LEFT_FOOT_INDEX"
        PoseLandmark.RIGHT_FOOT_INDEX -> "RIGHT_FOOT_INDEX"
        else -> "LANDMARK_$id"
    }

    private fun captureMocapFrameIfActive(pose: Pose) {
        if (!isRecordingMocap.get()) return
        val all = pose.allPoseLandmarks
        if (all.isEmpty()) return

        val mocapJoints = ArrayList<MocapJoint>(all.size)
        for (lm in all) {
            val p3 = lm.position3D
            mocapJoints.add(
                MocapJoint(
                    id = lm.landmarkType,
                    name = landmarkName(lm.landmarkType),
                    x = p3.x * VISION_SCALE,
                    y = p3.y * VISION_SCALE,
                    z = p3.z * VISION_SCALE,
                    vis = lm.inFrameLikelihood
                )
            )
        }

        val now = System.currentTimeMillis()
        val elapsedMs = (now - mocapStartMs).coerceAtLeast(0L)
        val modeTag = if (streamMode == 0) "depth" else "front_camera"
        var totalFrames: Int
        var reachedCap = false
        synchronized(mocapLock) {
            if (mocapFrames.size < MAX_MOCAP_FRAMES) {
                mocapFrames.add(MocapFrame(elapsedMs, modeTag, mocapJoints))
            } else {
                reachedCap = true
            }
            totalFrames = mocapFrames.size
        }

        if (reachedCap) {
            isRecordingMocap.set(false)
        }

        val sec = elapsedMs / 1000L
        val mm = sec / 60L
        val ss = sec % 60L
        val timeLabel = String.format(Locale.US, "%02d:%02d", mm, ss)
        runOnUiThread {
            if (reachedCap) {
                btnRecordMocap.text = "● Rekam Mocap"
                mocapRecBadge.visibility = View.GONE
                mocapStatusText.text = "Batas $MAX_MOCAP_FRAMES frame tercapai · Siap Simpan / Share"
            } else if (isRecordingMocap.get()) {
                mocapRecBadge.text = "● REC $timeLabel ($totalFrames f)"
                mocapStatusText.text = "Merekam tulang: $totalFrames frame ($timeLabel) · ${mocapJoints.size} sendi"
            }
        }
    }

    private fun toggleMocapRecording() {
        if (isRecordingMocap.compareAndSet(true, false)) {
            val count: Int
            synchronized(mocapLock) { count = mocapFrames.size }
            btnRecordMocap.text = "● Rekam Mocap"
            mocapRecBadge.visibility = View.GONE
            mocapStatusText.text = if (count > 0) {
                "Selesai: $count frame tulang terekam. Tekan Simpan / Share atau Salin JSON."
            } else {
                "Belum ada kerangka tulang terdeteksi saat merekam."
            }
            return
        }

        synchronized(mocapLock) {
            mocapFrames.clear()
        }
        mocapStartMs = System.currentTimeMillis()
        isRecordingMocap.set(true)
        btnRecordMocap.text = "■ Stop Rekam"
        mocapRecBadge.text = "● REC 00:00 (0 f)"
        mocapRecBadge.visibility = View.VISIBLE
        mocapStatusText.text = "Merekam tulang (0 frame)... Arahkan badan ke kamera."
    }

    private fun buildMocapJson(): String? {
        val snapshot: List<MocapFrame>
        synchronized(mocapLock) {
            if (mocapFrames.isEmpty()) return null
            snapshot = ArrayList(mocapFrames)
        }
        val sb = StringBuilder(snapshot.size * 1400)
        sb.append("{\n")
        sb.append("  \"app\": \"KinectOTGViewer\",\n")
        sb.append("  \"format\": \"mlkit-pose-33-mocap-v1\",\n")
        sb.append("  \"width\": 640,\n")
        sb.append("  \"height\": 480,\n")
        sb.append("  \"frameCount\": ").append(snapshot.size).append(",\n")
        sb.append("  \"frames\": [\n")
        for (i in snapshot.indices) {
            val f = snapshot[i]
            sb.append("    {\"tMs\":").append(f.tMs)
              .append(",\"mode\":\"").append(f.mode).append("\",\"joints\":[")
            for (j in f.joints.indices) {
                val jt = f.joints[j]
                sb.append("{\"id\":").append(jt.id)
                  .append(",\"name\":\"").append(jt.name)
                  .append("\",\"x\":").append(String.format(Locale.US, "%.2f", jt.x))
                  .append(",\"y\":").append(String.format(Locale.US, "%.2f", jt.y))
                  .append(",\"z\":").append(String.format(Locale.US, "%.2f", jt.z))
                  .append(",\"vis\":").append(String.format(Locale.US, "%.3f", jt.vis))
                  .append("}")
                if (j + 1 < f.joints.size) sb.append(",")
            }
            sb.append("]}")
            if (i + 1 < snapshot.size) sb.append(",")
            sb.append("\n")
        }
        sb.append("  ]\n}")
        return sb.toString()
    }

    private fun saveAndShareMocap() {
        val json = buildMocapJson()
        if (json == null) {
            Toast.makeText(this, "Rekam tulang terlebih dahulu sebelum menyimpan", Toast.LENGTH_SHORT).show()
            return
        }
        try {
            val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
            val fileName = "kinect_mocap_$stamp.json"
            val dir = File(getExternalFilesDir(null) ?: filesDir, "Mocap").apply { mkdirs() }
            val outFile = File(dir, fileName)
            outFile.writeText(json, Charsets.UTF_8)

            var downloadSaved = false
            if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.Q) {
                try {
                    val cv = ContentValues().apply {
                        put(MediaStore.Downloads.DISPLAY_NAME, fileName)
                        put(MediaStore.Downloads.MIME_TYPE, "application/json")
                        put(MediaStore.Downloads.RELATIVE_PATH, Environment.DIRECTORY_DOWNLOADS + "/KinectMocap")
                    }
                    val uri = contentResolver.insert(MediaStore.Downloads.EXTERNAL_CONTENT_URI, cv)
                    if (uri != null) {
                        contentResolver.openOutputStream(uri)?.use { os ->
                            os.write(json.toByteArray(Charsets.UTF_8))
                        }
                        downloadSaved = true
                    }
                } catch (_: Exception) {
                }
            }

            mocapStatusText.text = if (downloadSaved) {
                "Tersimpan ke Download/KinectMocap/$fileName"
            } else {
                "Tersimpan: ${outFile.absolutePath}"
            }

            val shareUri = FileProvider.getUriForFile(this, "${packageName}.fileprovider", outFile)
            val shareIntent = Intent(Intent.ACTION_SEND).apply {
                type = "application/json"
                putExtra(Intent.EXTRA_STREAM, shareUri)
                putExtra(Intent.EXTRA_SUBJECT, fileName)
                addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
            }
            startActivity(Intent.createChooser(shareIntent, "Bagikan / Simpan Data Mocap JSON"))
        } catch (e: Exception) {
            Toast.makeText(this, "Gagal menyimpan mocap: ${e.message}", Toast.LENGTH_LONG).show()
        }
    }

    private fun copyMocapJson() {
        val json = buildMocapJson()
        if (json == null) {
            Toast.makeText(this, "Belum ada data mocap untuk disalin", Toast.LENGTH_SHORT).show()
            return
        }
        if (json.length > 450_000) {
            Toast.makeText(this, "Data terlalu panjang untuk clipboard, gunakan Simpan / Share", Toast.LENGTH_LONG).show()
            return
        }
        val cb = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
        cb.setPrimaryClip(ClipData.newPlainText("KinectMocapJSON", json))
        Toast.makeText(this, "Data Mocap JSON disalin ke clipboard", Toast.LENGTH_SHORT).show()
    }

    private fun triggerAsyncVision(sourceBitmap: Bitmap, skipFace: Boolean = false) {
        if (!isVisionBusy.compareAndSet(false, true)) return
        visionWorkCanvas.drawBitmap(sourceBitmap, null, visionWorkDstRect, visionScalePaint)
        val image = InputImage.fromBitmap(visionWorkBitmap, 0)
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
        poseDetector.process(image).addOnSuccessListener { pose ->
            captureMocapFrameIfActive(pose)
            val bones = ArrayList<FloatArray>(pairs.size)
            for ((aType, bType) in pairs) {
                val a = pose.getPoseLandmark(aType)
                val b = pose.getPoseLandmark(bType)
                if (a != null && b != null) {
                    bones.add(
                        floatArrayOf(
                            a.position.x * VISION_SCALE,
                            a.position.y * VISION_SCALE,
                            b.position.x * VISION_SCALE,
                            b.position.y * VISION_SCALE
                        )
                    )
                }
            }
            val joints = pose.allPoseLandmarks.map {
                floatArrayOf(it.position.x * VISION_SCALE, it.position.y * VISION_SCALE)
            }
            val activeFaces = if (skipFace) emptyList() else latestFaces
            latestOverlay = OverlaySnapshot(bones, joints, activeFaces)
            val nowUi = System.currentTimeMillis()
            val shouldUpdateText = !isRecordingMocap.get() &&
                (joints.size != lastShownJointCount || nowUi - lastMocapUiMs >= 300L)
            val frameCnt = if (shouldUpdateText) {
                lastMocapUiMs = nowUi
                lastShownJointCount = joints.size
                synchronized(mocapLock) { mocapFrames.size }
            } else {
                0
            }
            runOnUiThread {
                if (streamMode == 0 && !depthUiPending.get()) {
                    renderDepthWithCachedOverlay()
                } else if (streamMode == 1 && frontCamActive.get() && !frontUiPending.get()) {
                    renderFrontWithCachedOverlay()
                }
                if (shouldUpdateText) {
                    mocapStatusText.text = "Mocap siap · ${frameCnt} frame tersimpan · Sendi aktif: ${joints.size}"
                }
            }
            isVisionBusy.set(false)
        }.addOnFailureListener {
            isVisionBusy.set(false)
        }
    }

    private fun triggerAsyncFace(sourceBitmap: Bitmap) {
        if (!isFaceBusy.compareAndSet(false, true)) return
        faceWorkCanvas.drawBitmap(sourceBitmap, null, visionWorkDstRect, visionScalePaint)
        val image = InputImage.fromBitmap(faceWorkBitmap, 0)
        faceDetector.process(image).addOnSuccessListener { faces ->
            val scale = VISION_SCALE.toInt()
            val rects = faces.map { f ->
                val b = f.boundingBox
                android.graphics.Rect(b.left * scale, b.top * scale, b.right * scale, b.bottom * scale)
            }
            latestFaces = rects
            val cur = latestOverlay
            latestOverlay = OverlaySnapshot(cur.bones, cur.joints, rects)
        }.addOnCompleteListener {
            isFaceBusy.set(false)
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
        stopFrontCamera()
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
