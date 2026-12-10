#include <jni.h>
#include <android/log.h>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <poll.h>
#include <algorithm>
#include <atomic>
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
static constexpr int PIXELS = WIDTH * HEIGHT;
static constexpr int DEPTH_PACKED_SIZE = 422400;
static constexpr int ISO_PKT_SIZE = 1920;
static constexpr int ISO_PKTS_PER_URB = 16;
static constexpr int NUM_URBS_PER_EP = 4;

static std::atomic<bool> g_running{false};
static int g_fd = -1;
static int g_mode = 2; // 0=Depth, 1=IR, 2=Dual
static uint16_t g_tag = 1;

static uint16_t g_depthMmLut[2048];
static uint8_t g_depthWork[DEPTH_PACKED_SIZE];
static int g_depthPos = 0;
static uint8_t g_irWork[PIXELS];
static int g_irPos = 0;

static uint8_t g_depthReadyBuf[DEPTH_PACKED_SIZE];
static uint8_t g_irReadyBuf[PIXELS];
static uint16_t g_depthUnpacked[PIXELS];
static std::mutex g_frameMutex;
static bool g_depthReady = false;
static bool g_irReady = false;
static std::thread g_usbThread;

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
        if (mm < 450 || mm > 4000) {
            rgbaOut[o + 0] = 7;
            rgbaOut[o + 1] = 9;
            rgbaOut[o + 2] = 14;
            rgbaOut[o + 3] = 255;
        } else {
            float t = 1.0f - static_cast<float>(mm - 450) / 3550.0f;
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

    uint8_t nibble = data[3] & 0x0F;
    bool sof = (nibble == 0x01);
    bool eof = (nibble == 0x05);
    const uint8_t* payload = data + 12;
    int plen = len - 12;

    if (isDepth) {
        if (sof) g_depthPos = 0;
        int copy = std::min(plen, DEPTH_PACKED_SIZE - g_depthPos);
        if (copy > 0) {
            std::memcpy(g_depthWork + g_depthPos, payload, copy);
            g_depthPos += copy;
        }
        if ((eof && g_depthPos >= 100000) || g_depthPos >= DEPTH_PACKED_SIZE) {
            std::lock_guard<std::mutex> lock(g_frameMutex);
            std::memcpy(g_depthReadyBuf, g_depthWork, DEPTH_PACKED_SIZE);
            g_depthReady = true;
            if (!eof) g_depthPos = 0;
        }
    } else {
        if (sof) g_irPos = 0;
        int copy = std::min(plen, PIXELS - g_irPos);
        if (copy > 0) {
            std::memcpy(g_irWork + g_irPos, payload, copy);
            g_irPos += copy;
        }
        if ((eof && g_irPos >= 80000) || g_irPos >= PIXELS) {
            std::lock_guard<std::mutex> lock(g_frameMutex);
            std::memcpy(g_irReadyBuf, g_irWork, PIXELS);
            g_irReady = true;
            if (!eof) g_irPos = 0;
        }
    }
}

static void usbIsoThreadMain() {
    std::vector<usbdevfs_urb*> urbs;
    std::vector<uint8_t*> buffers;

    auto submitIsoEp = [&](uint8_t epAddr) {
        for (int i = 0; i < NUM_URBS_PER_EP; ++i) {
            size_t urbSz = sizeof(usbdevfs_urb) + ISO_PKTS_PER_URB * sizeof(usbdevfs_iso_packet_desc);
            auto* urb = static_cast<usbdevfs_urb*>(std::calloc(1, urbSz));
            auto* buf = static_cast<uint8_t*>(std::malloc(ISO_PKT_SIZE * ISO_PKTS_PER_URB));
            urb->type = USBDEVFS_URB_TYPE_ISO;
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

    while (g_running.load()) {
        pollfd pfd{g_fd, POLLOUT, 0};
        int pr = poll(&pfd, 1, 100);
        if (pr <= 0) continue;

        usbdevfs_urb* completed = nullptr;
        while (g_running.load() && ioctl(g_fd, USBDEVFS_REAPURBNDELAY, &completed) == 0 && completed) {
            bool isDepth = (completed->endpoint == 0x82);
            auto* base = static_cast<uint8_t*>(completed->buffer);
            for (int p = 0; p < completed->number_of_packets; ++p) {
                int alen = static_cast<int>(completed->iso_frame_desc[p].actual_length);
                if (alen > 12) {
                    processIsoPacket(base + p * ISO_PKT_SIZE, alen, isDepth);
                }
            }
            if (g_running.load()) {
                ioctl(g_fd, USBDEVFS_SUBMITURB, completed);
            }
        }
    }

    for (auto* u : urbs) {
        ioctl(g_fd, USBDEVFS_DISCARDURB, u);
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
    g_fd = fd;
    g_mode = mode;

    // Pilih Alternate Interface 1 pada Interface 0 untuk bandwidth Isochronous
    usbdevfs_setinterface setIf{0, 1};
    if (ioctl(g_fd, USBDEVFS_SETINTERFACE, &setIf) < 0) {
        LOGE("USBDEVFS_SETINTERFACE alt=1 gagal (tetap lanjut mencoba)");
    }

    ps1080WriteReg(g_fd, 0x0005, 0x0000);
    ps1080WriteReg(g_fd, 0x0006, 0x0000);

    if (g_mode == 0 || g_mode == 2) {
        ps1080WriteReg(g_fd, 0x0012, 0x0003); // 11-bit depth
        ps1080WriteReg(g_fd, 0x0013, 0x0001); // 640x480
        ps1080WriteReg(g_fd, 0x0014, 0x001E); // 30 fps
        ps1080WriteReg(g_fd, 0x0015, 0x0000);
        ps1080WriteReg(g_fd, 0x0105, 0x0000);
        ps1080WriteReg(g_fd, 0x0006, 0x0002); // Depth ON
    }

    if (g_mode == 1 || g_mode == 2) {
        ps1080WriteReg(g_fd, 0x000E, 0x0000); // 8-bit format
        ps1080WriteReg(g_fd, 0x0019, 0x0000); // IR 8-bit
        ps1080WriteReg(g_fd, 0x000C, 0x0001); // 640x480
        ps1080WriteReg(g_fd, 0x000D, 0x001E); // 30 fps
        ps1080WriteReg(g_fd, 0x0018, 0x0000);
        ps1080WriteReg(g_fd, 0x0106, 0x0000);
        ps1080WriteReg(g_fd, 0x0005, 0x0003); // IR ON
    }

    g_running.store(true);
    g_usbThread = std::thread(usbIsoThreadMain);
    LOGI("Kinect OTG usbfs dimulai FD=%d mode=%d (motor 0x02b0 nonaktif)", fd, mode);
    return 0;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_kinectviewer_otg_MainActivity_nativePollFrames(
        JNIEnv* env, jobject /*thiz*/, jobject depthBuf, jobject irBuf) {
    std::lock_guard<std::mutex> lock(g_frameMutex);
    int flags = 0;

    if (g_depthReady && (g_mode == 0 || g_mode == 2)) {
        auto* out = static_cast<uint8_t*>(env->GetDirectBufferAddress(depthBuf));
        if (out) {
            unpackDepth11Bit(g_depthReadyBuf, g_depthUnpacked);
            renderDepthRgba(g_depthUnpacked, out);
            flags |= 1;
        }
        g_depthReady = false;
    }

    if (g_irReady && (g_mode == 1 || g_mode == 2)) {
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
