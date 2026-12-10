#include <jni.h>
#include <android/log.h>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <poll.h>
#include <unistd.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#define LOG_TAG "KinectOTG"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

static constexpr int WIDTH = 640;
static constexpr int HEIGHT = 480;
static constexpr int IR_RAW_HEIGHT = 488; // Kinect 360 IR mengirim 640x488 (8 baris bawah metadata/padding)
static constexpr int PIXELS = WIDTH * HEIGHT;
static constexpr int IR_RAW_SIZE = WIDTH * IR_RAW_HEIGHT; // 312,320 byte
static constexpr int DEPTH_PACKED_SIZE = 422400; // 640*480*11/8
static constexpr int ISO_PKT_SIZE = 1920;
// 8 * 1920 = 15,360 byte (< 16 KB) agar aman di seluruh batas buffer usbfs kernel Android 9+
static constexpr int ISO_PKTS_PER_URB = 8;
static constexpr int NUM_URBS_PER_EP = 12;

struct StreamAssembly {
    bool synced = false;
    uint8_t expectedSeq = 0;
    int writePos = 0;
    int stride = 0;
    int lostInFrame = 0;
    int receivedPkts = 0;

    void reset() {
        synced = false;
        expectedSeq = 0;
        writePos = 0;
        stride = 0;
        lostInFrame = 0;
        receivedPkts = 0;
    }
};

static std::atomic<bool> g_running{false};
static int g_fd = -1;
static int g_mode = 2; // 0=Depth, 1=IR, 2=Dual
static uint16_t g_tag = 1;

static uint16_t g_depthMmLut[2048];
static uint8_t g_depthWork[DEPTH_PACKED_SIZE];
static uint8_t g_irWork[IR_RAW_SIZE];
static StreamAssembly g_depthAsm;
static StreamAssembly g_irAsm;

static uint8_t g_depthReadyBuf[DEPTH_PACKED_SIZE];
static uint8_t g_irReadyBuf[PIXELS];
static uint16_t g_depthUnpacked[PIXELS];
static std::mutex g_frameMutex;
static bool g_depthReady = false;
static bool g_irReady = false;
static std::thread g_usbThread;

static std::atomic<int> g_statDepthFps{0};
static std::atomic<int> g_statIrFps{0};
static std::atomic<int> g_statDepthPkt{0};
static std::atomic<int> g_statIrPkt{0};
static std::atomic<int> g_statDroppedFrames{0};
static std::atomic<int> g_statIsoErrors{0};
static std::atomic<int> g_statLastFlag{0};
static std::atomic<int> g_statActiveUrbs{0};

static int g_cntDepthFrames = 0;
static int g_cntIrFrames = 0;
static int g_cntDepthPkts = 0;
static int g_cntIrPkts = 0;
static int g_cntDropped = 0;
static int g_cntIsoErrors = 0;
static int g_lastFlagSeen = 0;

static void initDepthLut() {
    for (int i = 0; i < 2048; ++i) {
        if (i == 0 || i >= 2047) {
            g_depthMmLut[i] = 0;
        } else {
            double meters = 0.1236 * std::tan(static_cast<double>(i) / 2842.5 + 1.1863);
            int mm = static_cast<int>(meters * 1000.0);
            g_depthMmLut[i] = (mm > 0 && mm < 65535) ? static_cast<uint16_t>(mm) : 0;
        }
    }
}

static int ps1080WriteReg(int fd, uint16_t reg, uint16_t value) {
    uint8_t cmd[12];
    cmd[0] = 0x47; // 'G'
    cmd[1] = 0x4D; // 'M'
    cmd[2] = 0x02; cmd[3] = 0x00; // 2 words
    cmd[4] = 0x03; cmd[5] = 0x00; // write reg opcode
    cmd[6] = static_cast<uint8_t>(g_tag & 0xFF);
    cmd[7] = static_cast<uint8_t>((g_tag >> 8) & 0xFF);
    cmd[8] = static_cast<uint8_t>(reg & 0xFF);
    cmd[9] = static_cast<uint8_t>((reg >> 8) & 0xFF);
    cmd[10] = static_cast<uint8_t>(value & 0xFF);
    cmd[11] = static_cast<uint8_t>((value >> 8) & 0xFF);
    g_tag++;

    usbdevfs_ctrltransfer out{};
    out.bRequestType = 0x40; // Host-to-device vendor
    out.bRequest = 0x00;
    out.wValue = 0x0000;
    out.wIndex = 0x0000;
    out.wLength = sizeof(cmd);
    out.timeout = 1000;
    out.data = cmd;
    int rc = ioctl(fd, USBDEVFS_CONTROL, &out);
    if (rc < 0) return rc;

    uint8_t ack[512];
    usbdevfs_ctrltransfer in{};
    in.bRequestType = 0xC0; // Device-to-host vendor
    in.bRequest = 0x00;
    in.wValue = 0x0000;
    in.wIndex = 0x0000;
    in.wLength = sizeof(ack);
    in.timeout = 500;
    in.data = ack;
    ioctl(fd, USBDEVFS_CONTROL, &in);
    return 0;
}

static void unpackDepth11Bit(const uint8_t* src, uint16_t* dst) {
    const int groups = PIXELS / 8;
    int s = 0, d = 0;
    for (int i = 0; i < groups; ++i) {
        dst[d + 0] = ((src[s+0] << 3) | (src[s+1] >> 5)) & 0x7FF;
        dst[d + 1] = (((src[s+1] & 0x1F) << 6) | (src[s+2] >> 2)) & 0x7FF;
        dst[d + 2] = (((src[s+2] & 0x03) << 9) | (src[s+3] << 1) | (src[s+4] >> 7)) & 0x7FF;
        dst[d + 3] = (((src[s+4] & 0x7F) << 4) | (src[s+5] >> 4)) & 0x7FF;
        dst[d + 4] = (((src[s+5] & 0x0F) << 7) | (src[s+6] >> 1)) & 0x7FF;
        dst[d + 5] = (((src[s+6] & 0x01) << 10) | (src[s+7] << 2) | (src[s+8] >> 6)) & 0x7FF;
        dst[d + 6] = (((src[s+8] & 0x3F) << 5) | (src[s+9] >> 3)) & 0x7FF;
        dst[d + 7] = (((src[s+9] & 0x07) << 8) | src[s+10]) & 0x7FF;
        s += 11;
        d += 8;
    }
}

static void renderDepthRgba(const uint16_t* raw, uint8_t* rgbaOut) {
    for (int i = 0; i < PIXELS; ++i) {
        uint16_t mm = g_depthMmLut[raw[i] & 0x7FF];
        int o = i * 4;
        if (mm < 420 || mm > 4800) {
            rgbaOut[o + 0] = 7;
            rgbaOut[o + 1] = 9;
            rgbaOut[o + 2] = 14;
            rgbaOut[o + 3] = 255;
        } else {
            float t = 1.0f - static_cast<float>(mm - 420) / 4380.0f;
            rgbaOut[o + 0] = static_cast<uint8_t>(std::min(255.0f, std::max(0.0f, t * 255.0f)));
            rgbaOut[o + 1] = static_cast<uint8_t>(std::min(255.0f, std::max(0.0f, (1.0f - std::abs(t - 0.5f) * 2.0f) * 240.0f)));
            rgbaOut[o + 2] = static_cast<uint8_t>(std::min(255.0f, std::max(0.0f, (1.0f - t) * 230.0f)));
            rgbaOut[o + 3] = 255;
        }
    }
}

static void processIsoPacket(const uint8_t* data, int len, bool isDepth) {
    if (len <= 12) return;
    if (data[0] != 0x52 || data[1] != 0x42) return; // 'R' 'B'

    uint8_t flag = data[3];
    uint8_t nibble = flag & 0x0F;
    uint8_t seq = data[5];
    g_lastFlagSeen = static_cast<int>(flag);

    if (isDepth) g_cntDepthPkts++;
    else g_cntIrPkts++;

    if (nibble != 0x01 && nibble != 0x02 && nibble != 0x05) return;

    const uint8_t* payload = data + 12;
    int plen = len - 12;

    StreamAssembly& st = isDepth ? g_depthAsm : g_irAsm;
    uint8_t* workBuf = isDepth ? g_depthWork : g_irWork;
    const int capacity = isDepth ? DEPTH_PACKED_SIZE : IR_RAW_SIZE;
    const int defaultStride = isDepth ? 1760 : 1908;

    if (nibble == 0x01) {
        // Start of Frame (SOF)
        st.synced = true;
        st.writePos = 0;
        st.lostInFrame = 0;
        st.receivedPkts = 1;
        st.expectedSeq = static_cast<uint8_t>(seq + 1);
        st.stride = (plen > 0) ? plen : defaultStride;
    } else {
        if (!st.synced) return;
        uint8_t delta = static_cast<uint8_t>(seq - st.expectedSeq);
        if (delta > 0) {
            int stride = (st.stride > 0) ? st.stride : defaultStride;
            if (delta <= 140) {
                // Lompat offset tepat sesuai paket yang hilang agar baris tetap lurus sejajar
                st.writePos += static_cast<int>(delta) * stride;
                st.lostInFrame += static_cast<int>(delta);
            } else {
                st.synced = false;
                g_cntDropped++;
                return;
            }
        }
        st.expectedSeq = static_cast<uint8_t>(seq + 1);
        st.receivedPkts++;
        if (nibble == 0x02 && plen > 0) {
            st.stride = plen;
        }
    }

    if (st.writePos < capacity) {
        int copy = std::min(plen, capacity - st.writePos);
        if (copy > 0) {
            std::memcpy(workBuf + st.writePos, payload, copy);
            st.writePos += copy;
        }
    } else {
        st.writePos += plen;
    }

    if (nibble == 0x05) {
        // End of Frame (EOF) — tetap tampilkan meski ada paket OTG yang terlewat asalkan >= 8 paket valid
        bool validFrame = (st.receivedPkts >= 8 && st.writePos >= 12000);
        st.synced = false;
        if (validFrame) {
            std::lock_guard<std::mutex> lock(g_frameMutex);
            if (isDepth) {
                std::memcpy(g_depthReadyBuf, g_depthWork, DEPTH_PACKED_SIZE);
                g_depthReady = true;
                g_cntDepthFrames++;
            } else {
                std::memcpy(g_irReadyBuf, g_irWork, PIXELS);
                g_irReady = true;
                g_cntIrFrames++;
            }
        } else {
            g_cntDropped++;
        }
    }
}

static void usbIsoThreadMain() {
    std::vector<usbdevfs_urb*> urbs;
    std::vector<uint8_t*> buffers;

    g_depthAsm.reset();
    g_irAsm.reset();
    g_cntDepthFrames = 0;
    g_cntIrFrames = 0;
    g_cntDepthPkts = 0;
    g_cntIrPkts = 0;
    g_cntDropped = 0;
    g_cntIsoErrors = 0;
    g_lastFlagSeen = 0;

    auto submitIsoEp = [&](uint8_t epAddr) {
        for (int i = 0; i < NUM_URBS_PER_EP; ++i) {
            size_t urbSz = sizeof(usbdevfs_urb) + ISO_PKTS_PER_URB * sizeof(usbdevfs_iso_packet_desc);
            auto* urb = static_cast<usbdevfs_urb*>(std::calloc(1, urbSz));
            auto* buf = static_cast<uint8_t*>(std::malloc(ISO_PKT_SIZE * ISO_PKTS_PER_URB));
            urb->type = USBDEVFS_URB_TYPE_ISO;
            urb->flags = USBDEVFS_URB_ISO_ASAP;
            urb->endpoint = epAddr;
            urb->buffer = buf;
            urb->buffer_length = ISO_PKT_SIZE * ISO_PKTS_PER_URB;
            urb->number_of_packets = ISO_PKTS_PER_URB;
            for (int p = 0; p < ISO_PKTS_PER_URB; ++p) {
                urb->iso_frame_desc[p].length = ISO_PKT_SIZE;
            }
            if (ioctl(g_fd, USBDEVFS_SUBMITURB, urb) == 0) {
                urbs.push_back(urb);
                buffers.push_back(buf);
            } else {
                std::free(buf);
                std::free(urb);
            }
        }
    };

    if (g_mode == 0 || g_mode == 2) submitIsoEp(0x82); // Depth EP
    if (g_mode == 1 || g_mode == 2) submitIsoEp(0x81); // IR EP
    g_statActiveUrbs.store(static_cast<int>(urbs.size()));

    auto lastStatTick = std::chrono::steady_clock::now();

    while (g_running.load()) {
        pollfd pfd{g_fd, POLLOUT, 0};
        int pr = poll(&pfd, 1, 100);
        if (pr > 0) {
            usbdevfs_urb* completed = nullptr;
            while (g_running.load() && ioctl(g_fd, USBDEVFS_REAPURBNDELAY, &completed) == 0 && completed) {
                bool isDepth = (completed->endpoint == 0x82);
                auto* base = static_cast<uint8_t*>(completed->buffer);
                for (int p = 0; p < completed->number_of_packets; ++p) {
                    const auto& desc = completed->iso_frame_desc[p];
                    if (desc.status != 0) {
                        g_cntIsoErrors++;
                    }
                    // Tetap proses paket pendek/parsial selama actual_length > 12 dan berheader RB
                    if (desc.actual_length > 12 && desc.actual_length <= ISO_PKT_SIZE) {
                        processIsoPacket(base + p * ISO_PKT_SIZE, static_cast<int>(desc.actual_length), isDepth);
                    }
                    completed->iso_frame_desc[p].length = ISO_PKT_SIZE;
                    completed->iso_frame_desc[p].actual_length = 0;
                    completed->iso_frame_desc[p].status = 0;
                }
                if (g_running.load()) {
                    completed->flags = USBDEVFS_URB_ISO_ASAP;
                    ioctl(g_fd, USBDEVFS_SUBMITURB, completed);
                }
            }
        }

        auto now = std::chrono::steady_clock::now();
        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastStatTick).count() >= 1000) {
            lastStatTick = now;
            g_statDepthFps.store(g_cntDepthFrames);
            g_statIrFps.store(g_cntIrFrames);
            g_statDepthPkt.store(g_cntDepthPkts);
            g_statIrPkt.store(g_cntIrPkts);
            g_statDroppedFrames.store(g_cntDropped);
            g_statIsoErrors.store(g_cntIsoErrors);
            g_statLastFlag.store(g_lastFlagSeen);
            g_cntDepthFrames = 0;
            g_cntIrFrames = 0;
            g_cntDepthPkts = 0;
            g_cntIrPkts = 0;
            g_cntDropped = 0;
            g_cntIsoErrors = 0;
        }
    }

    for (auto* u : urbs) {
        ioctl(g_fd, USBDEVFS_DISCARDURB, u);
    }
    // Reap sisa URB yang dibatalkan sebelum free agar tidak bentrok saat ganti mode
    usbdevfs_urb* reaped = nullptr;
    for (int tries = 0; tries < 40; ++tries) {
        if (ioctl(g_fd, USBDEVFS_REAPURBNDELAY, &reaped) == 0 && reaped) {
            continue;
        }
        usleep(1000);
    }
    for (auto* u : urbs) {
        std::free(u);
    }
    for (auto* b : buffers) {
        std::free(b);
    }
}

extern "C" JNIEXPORT jint JNICALL
Java_com_kinectviewer_otg_MainActivity_nativeStartKinect(
        JNIEnv* /*env*/, jobject /*thiz*/, jint fd, jint mode) {
    if (g_running.load()) {
        g_running.store(false);
        if (g_usbThread.joinable()) g_usbThread.join();
    }

    initDepthLut();
    {
        std::lock_guard<std::mutex> lock(g_frameMutex);
        g_depthReady = false;
        g_irReady = false;
        std::memset(g_depthWork, 0, sizeof(g_depthWork));
        std::memset(g_irWork, 0, sizeof(g_irWork));
    }

    g_fd = fd;
    g_mode = mode;

    // Pilih Alternate Interface 1 pada Interface 0 untuk bandwidth Isochronous
    usbdevfs_setinterface setIf{0, 1};
    if (ioctl(g_fd, USBDEVFS_SETINTERFACE, &setIf) < 0) {
        LOGE("USBDEVFS_SETINTERFACE alt=1 gagal (tetap lanjut mencoba)");
    }

    // Matikan stream terlebih dahulu sebelum konfigurasi register PS1080
    ps1080WriteReg(g_fd, 0x0005, 0x0000);
    ps1080WriteReg(g_fd, 0x0006, 0x0000);
    usleep(10000);

    if (g_mode == 0 || g_mode == 2) {
        ps1080WriteReg(g_fd, 0x0105, 0x0000); // Mirror off
        ps1080WriteReg(g_fd, 0x0012, 0x0003); // 11-bit depth
        ps1080WriteReg(g_fd, 0x0013, 0x0001); // 640x480
        ps1080WriteReg(g_fd, 0x0014, 0x001E); // 30 fps
        ps1080WriteReg(g_fd, 0x0015, 0x0000);
        ps1080WriteReg(g_fd, 0x0016, 0x0000);
        ps1080WriteReg(g_fd, 0x0017, 0x0000);
        ps1080WriteReg(g_fd, 0x0006, 0x0002); // Depth ON
    }

    if (g_mode == 1 || g_mode == 2) {
        ps1080WriteReg(g_fd, 0x0106, 0x0000); // Mirror off
        ps1080WriteReg(g_fd, 0x000C, 0x0000); // Format 8-bit raw/Bayer
        ps1080WriteReg(g_fd, 0x000D, 0x0001); // Resolusi 640x488 (medium)
        ps1080WriteReg(g_fd, 0x000E, 0x001E); // 30 fps (0x1E)
        ps1080WriteReg(g_fd, 0x0019, 0x0000); // IR 8-bit
        ps1080WriteReg(g_fd, 0x0005, 0x0003); // IR Stream ON
    }

    g_running.store(true);
    g_usbThread = std::thread(usbIsoThreadMain);
    LOGI("Kinect OTG usbfs dimulai FD=%d mode=%d (motor 0x02b0 nonaktif)", fd, mode);
    return 0;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_kinectviewer_otg_MainActivity_nativePollFrames(
        JNIEnv* env, jobject /*thiz*/, jobject depthBuf, jobject irBuf,
        jboolean allowDepth, jboolean allowIr) {
    std::lock_guard<std::mutex> lock(g_frameMutex);
    int flags = 0;

    if (allowDepth && g_depthReady && (g_mode == 0 || g_mode == 2)) {
        auto* out = static_cast<uint8_t*>(env->GetDirectBufferAddress(depthBuf));
        if (out) {
            unpackDepth11Bit(g_depthReadyBuf, g_depthUnpacked);
            renderDepthRgba(g_depthUnpacked, out);
            flags |= 1;
        }
        g_depthReady = false;
    }

    if (allowIr && g_irReady && (g_mode == 1 || g_mode == 2)) {
        auto* out = static_cast<uint8_t*>(env->GetDirectBufferAddress(irBuf));
        if (out) {
            for (int i = 0; i < PIXELS; ++i) {
                uint8_t v = g_irReadyBuf[i];
                out[i * 4 + 0] = v;
                out[i * 4 + 1] = v;
                out[i * 4 + 2] = v;
                out[i * 4 + 3] = 255;
            }
            flags |= 2;
        }
        g_irReady = false;
    }
    return flags;
}

extern "C" JNIEXPORT void JNICALL
Java_com_kinectviewer_otg_MainActivity_nativeGetStats(
        JNIEnv* env, jobject /*thiz*/, jintArray outArr) {
    if (!outArr || env->GetArrayLength(outArr) < 8) return;
    jint vals[8] = {
        g_statDepthFps.load(),
        g_statIrFps.load(),
        g_statDepthPkt.load(),
        g_statIrPkt.load(),
        g_statDroppedFrames.load(),
        g_statIsoErrors.load(),
        g_statLastFlag.load(),
        g_statActiveUrbs.load()
    };
    env->SetIntArrayRegion(outArr, 0, 8, vals);
}

extern "C" JNIEXPORT void JNICALL
Java_com_kinectviewer_otg_MainActivity_nativeStopKinect(
        JNIEnv* /*env*/, jobject /*thiz*/) {
    g_running.store(false);
    if (g_usbThread.joinable()) g_usbThread.join();
    if (g_fd >= 0) {
        ps1080WriteReg(g_fd, 0x0005, 0x0000);
        ps1080WriteReg(g_fd, 0x0006, 0x0000);
        g_fd = -1;
    }
    LOGI("Kinect OTG dihentikan.");
}
