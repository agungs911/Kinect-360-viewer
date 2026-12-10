package com.kinectviewer.otg

import android.app.PendingIntent
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.hardware.usb.UsbDevice
import android.hardware.usb.UsbDeviceConnection
import android.hardware.usb.UsbManager
import android.os.Build
import android.os.Bundle
import android.view.View
import android.widget.Button
import android.widget.ImageView
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import com.google.mlkit.vision.common.InputImage
import com.google.mlkit.vision.face.FaceDetection
import com.google.mlkit.vision.face.FaceDetectorOptions
import com.google.mlkit.vision.pose.PoseDetection
import com.google.mlkit.vision.pose.PoseLandmark
import com.google.mlkit.vision.pose.defaults.PoseDetectorOptions
import java.nio.ByteBuffer
import java.util.concurrent.atomic.AtomicBoolean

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

    private var usbConnection: UsbDeviceConnection? = null
    private val isStreaming = AtomicBoolean(false)
    private val isVisionBusy = AtomicBoolean(false)
    private var streamMode = 2 // 0 = Depth, 1 = IR, 2 = Dual Depth + IR

    private val depthBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val irBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val irOverlayBitmap = Bitmap.createBitmap(640, 480, Bitmap.Config.ARGB_8888)
    private val depthRgba = ByteBuffer.allocateDirect(640 * 480 * 4)
    private val irRgba = ByteBuffer.allocateDirect(640 * 480 * 4)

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

    private external fun nativeStartKinect(fd: Int, mode: Int): Int
    private external fun nativePollFrames(depthOut: ByteBuffer, irOut: ByteBuffer): Int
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
                stopStream()
                statusText.text = "Sensor Kinect dilepas dari port USB OTG"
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

        findViewById<Button>(R.id.btnConnect).setOnClickListener { scanAndRequestKinect() }
        findViewById<Button>(R.id.btnModeDepth).setOnClickListener { switchMode(0) }
        findViewById<Button>(R.id.btnModeIr).setOnClickListener { switchMode(1) }
        findViewById<Button>(R.id.btnModeBoth).setOnClickListener { switchMode(2) }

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

    private fun switchMode(newMode: Int) {
        streamMode = newMode
        updateViewVisibility()
        if (isStreaming.get()) {
            stopStream()
            scanAndRequestKinect()
        }
    }

    private fun updateViewVisibility() {
        depthView.visibility = if (streamMode == 0 || streamMode == 2) View.VISIBLE else View.GONE
        irView.visibility = if (streamMode == 1 || streamMode == 2) View.VISIBLE else View.GONE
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
        val conn = usbManager.openDevice(device)
        if (conn == null) {
            statusText.text = "Gagal membuka USB file descriptor Kinect"
            return
        }
        usbConnection = conn

        // Klaim interface 0 saja (Kamera Depth & IR) — lewati motor 0x02b0
        val camInterface = device.getInterface(0)
        if (!conn.claimInterface(camInterface, true)) {
            statusText.text = "Gagal klaim Interface 0 kamera Kinect"
            conn.close()
            return
        }

        val rc = nativeStartKinect(conn.fileDescriptor, streamMode)
        if (rc != 0) {
            statusText.text = "Inisialisasi PS1080 gagal (kode $rc)"
            return
        }

        isStreaming.set(true)
        statusText.text = "Streaming Aktif · Kinect 360 (640x480) · FD=${conn.fileDescriptor}"

        Thread {
            while (isStreaming.get()) {
                val updated = nativePollFrames(depthRgba, irRgba)
                if (updated > 0) {
                    runOnUiThread {
                        if ((updated and 1) != 0) {
                            depthRgba.rewind()
                            depthBitmap.copyPixelsFromBuffer(depthRgba)
                            depthView.setImageBitmap(depthBitmap)
                        }
                        if ((updated and 2) != 0) {
                            irRgba.rewind()
                            irBitmap.copyPixelsFromBuffer(irRgba)
                            runFaceAndMocapOverlay(irBitmap)
                        }
                    }
                } else {
                    Thread.sleep(4)
                }
            }
        }.start()
    }

    private fun runFaceAndMocapOverlay(srcBitmap: Bitmap) {
        if (!isVisionBusy.compareAndSet(false, true)) {
            irView.setImageBitmap(srcBitmap)
            return
        }
        val image = InputImage.fromBitmap(srcBitmap, 0)
        poseDetector.process(image).addOnSuccessListener { pose ->
            faceDetector.process(image).addOnSuccessListener { faces ->
                val canvas = Canvas(irOverlayBitmap)
                canvas.drawBitmap(srcBitmap, 0f, 0f, null)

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
                for ((aType, bType) in pairs) {
                    val a = pose.getPoseLandmark(aType)
                    val b = pose.getPoseLandmark(bType)
                    if (a != null && b != null) {
                        canvas.drawLine(a.position.x, a.position.y, b.position.x, b.position.y, bonePaint)
                    }
                }
                for (lm in pose.allPoseLandmarks) {
                    canvas.drawCircle(lm.position.x, lm.position.y, 4.5f, jointPaint)
                }
                for (face in faces) {
                    canvas.drawRect(face.boundingBox, facePaint)
                }
                irView.setImageBitmap(irOverlayBitmap)
            }.addOnCompleteListener {
                isVisionBusy.set(false)
            }
        }.addOnFailureListener {
            isVisionBusy.set(false)
        }
    }

    private fun stopStream() {
        isStreaming.set(false)
        nativeStopKinect()
        usbConnection?.close()
        usbConnection = null
    }

    override fun onDestroy() {
        super.onDestroy()
        stopStream()
        unregisterReceiver(usbReceiver)
    }
}
