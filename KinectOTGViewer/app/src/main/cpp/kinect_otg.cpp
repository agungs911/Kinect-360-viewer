#include <jni.h>
#include <android/log.h>
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <cerrno>
#include <poll.h>
#include <unistd.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#define LOG_TAG "KinectOTG"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)

static constexpr int WIDTH = 640;
static constexpr int HEIGHT = 480;
static constexpr int IR_RAW_HEIGHT = 488; // Kinect 360 IR mengirim 640x488 (8 baris bawah metadata)
static constexpr int PIXELS = WIDTH * HEIGHT;
static constexpr int IR_RAW_SIZE = WIDTH * IR_RAW_HEIGHT; // 312,320 byte
static constexpr int DEPTH_PACKED_SIZE = 422400; // 640*480*11/8 (240 paket x 1760B)
static constexpr int NUM_URBS_PER_EP = 20;

struct StreamAssembly {
    bool synced = false;
    uint8_t expectedSeq = 0;
    int writePos = 0;
    int stride = 0;
    int receivedPkts = 0;

    void reset() {
        synced = false;
        expectedSeq = 0;
        writePos = 0;
        stride = 0;
        receivedPkts = 0;
    }
};

static std::atomic<bool> g_running{false};
static int g_fd = -1;
static int g_mode = 2; // 0=Depth, 1=IR, 2=Dual TDM
static uint8_t g_epDepth = 0x82;
static uint8_t g_epIr = 0x81;
static int g_pktDepth = 1920;
static int g_pktIr = 1920;
static uint16_t g_tag = 1;

static uint16_t g_depthMmLut[2048];
static uint8_t g_depthWork[DEPTH_PACKED_SIZE];
static uint8_t g_irWork[IR_RAW_SIZE];
static StreamAssembly g_depthAsm;
static StreamAssembly g_irAsm;

static uint8_t g_depthReadyBuf[DEPTH_PACKED_SIZE];
static uint8_t g_irReadyBuf[PIXELS];
static uint8_t g_depthScratch[DEPTH_PACKED_SIZE];
static uint8_t g_irScratch[PIXELS];
static uint16_t g_depthUnpacked[PIXELS];
static std::mutex g_frameMutex;
static bool g_depthReady = false;
static bool g_irReady = false;
static std::thread g_usbThread;

static int g_tdmPhase = 0; // 0=Depth, 1=IR saat g_mode==2
static bool g_tdmGotFrame = false;

static std::atomic<int> g_statDepthFps{0};
static std::atomic<int> g_statIrFps{0};
static std::atomic<int> g_statDepthPkt{0};
static std::atomic<int> g_statIrPkt{0};
static std::atomic<int> g_statDroppedFrames{0};
static std::atomic<int> g_statIsoErrors{0};
static std::atomic<int> g_statLastFlag{0};
static std::atomic<int> g_statActiveUrbs{0};
static std::atomic<int> g_statRegErrors{0};
static std::atomic<int> g_statLastPktLen{0};
static std::atomic<int> g_statRecoveries{0};
static std::atomic<int> g_statVerifiedAlt{-1};

static std::mutex g_logMutex;
static std::string g_initLog;

static void clearInitLog() {
    std::lock_guard<std::mutex> lock(g_logMutex);
    g_initLog.clear();
}

static void appendInitLog(const char* line) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    if (g_initLog.size() > 7000) {
        size_t cut = g_initLog.find('\n', g_initLog.size() - 4500);
        if (cut != std::string::npos) {
            g_initLog.erase(0, cut + 1);
        } else {
            g_initLog.erase(0, g_initLog.size() - 4000);
        }
    }
    g_initLog.append(line);
    g_initLog.push_back('\n');
}

static int g_cntDepthFrames = 0;
static int g_cntIrFrames = 0;
static int g_cntDepthPkts = 0;
static int g_cntIrPkts = 0;
static int g_cntDropped = 0;
static int g_cntIsoErrors = 0;
static int g_lastFlagSeen = 0;
static int g_lastPktLenSeen = 0;
static long long g_lastValidPktMs = 0;

static long long nowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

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

static int usbGetInterface(int fd, uint16_t intfIndex, int* outErrno) {
    // Linux usbdevice_fs.h tidak punya USBDEVFS_GETINTERFACE; gunakan standard USB GET_INTERFACE (0x81, 0x0A)
    uint8_t alt = 0xFF;
    usbdevfs_ctrltransfer ctrl{};
    ctrl.bRequestType = 0x81; // DIR_IN | STANDARD | RECIPIENT_INTERFACE
    ctrl.bRequest = 0x0A;     // USB_REQ_GET_INTERFACE
    ctrl.wValue = 0x0000;
    ctrl.wIndex = intfIndex;
    ctrl.wLength = 1;
    ctrl.timeout = 250;
    ctrl.data = &alt;
    int rc = ioctl(fd, USBDEVFS_CONTROL, &ctrl);
    if (outErrno) *outErrno = (rc < 0) ? errno : 0;
    if (rc < 1) return -1;
    return static_cast<int>(alt);
}

static int ps1080ReadReg(int fd, uint16_t reg, uint16_t* outVal) {
    uint16_t reqTag = g_tag++;
    uint8_t cmd[10];
    cmd[0] = 0x47; // 'G'
    cmd[1] = 0x4D; // 'M'
    cmd[2] = 0x01; cmd[3] = 0x00; // 1 word
    cmd[4] = 0x02; cmd[5] = 0x00; // read reg opcode
    cmd[6] = static_cast<uint8_t>(reqTag & 0xFF);
    cmd[7] = static_cast<uint8_t>((reqTag >> 8) & 0xFF);
    cmd[8] = static_cast<uint8_t>(reg & 0xFF);
    cmd[9] = static_cast<uint8_t>((reg >> 8) & 0xFF);

    usbdevfs_ctrltransfer out{};
    out.bRequestType = 0x40;
    out.bRequest = 0x00;
    out.wValue = 0x0000;
    out.wIndex = 0x0000;
    out.wLength = sizeof(cmd);
    out.timeout = 400;
    out.data = cmd;
    int outRc = ioctl(fd, USBDEVFS_CONTROL, &out);
    if (outRc < 0) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "READ 0x%04x -> OUT ERR rc=%d errno=%d", reg, outRc, errno);
        LOGE("%s", buf);
        appendInitLog(buf);
        return -1;
    }

    uint8_t ack[512]{};
    int inRc = -1;
    int inErrno = 0;
    int tries = 0;
    for (int attempt = 0; attempt < 12; ++attempt) {
        usbdevfs_ctrltransfer in{};
        in.bRequestType = 0xC0;
        in.bRequest = 0x00;
        in.wValue = 0x0000;
        in.wIndex = 0x0000;
        in.wLength = sizeof(ack);
        in.timeout = 250;
        in.data = ack;
        inRc = ioctl(fd, USBDEVFS_CONTROL, &in);
        inErrno = (inRc < 0) ? errno : 0;
        tries++;
        if (inRc == 0 || inRc == 512 || (inRc < 0 && (inErrno == EAGAIN || inErrno == ETIMEDOUT))) {
            usleep(2000);
            continue;
        }
        break;
    }

    bool validRb = (inRc >= 4 && ack[0] == 0x52 && ack[1] == 0x42);
    uint16_t ackStatus = (inRc >= 10) ? (static_cast<uint16_t>(ack[8]) | (static_cast<uint16_t>(ack[9]) << 8)) : 0xFFFF;
    uint16_t val = (inRc >= 12) ? (static_cast<uint16_t>(ack[10]) | (static_cast<uint16_t>(ack[11]) << 8)) : 0;
    if (outVal) *outVal = val;

    char buf[192];
    std::snprintf(buf, sizeof(buf),
                  "PROBE 0x%04x -> in=%d hdr=0x%02x%02x st=%u val=0x%04x tries=%d errno=%d",
                  reg, inRc, ack[0], ack[1], ackStatus, val, tries, inErrno);
    LOGI("%s", buf);
    appendInitLog(buf);
    return (validRb && ackStatus == 0) ? 0 : -1;
}

static int ps1080WriteReg(int fd, uint16_t reg, uint16_t value, bool logToInit = true) {
    uint16_t reqTag = g_tag++;
    uint8_t cmd[12];
    cmd[0] = 0x47; // 'G'
    cmd[1] = 0x4D; // 'M'
    cmd[2] = 0x02; cmd[3] = 0x00; // 2 words
    cmd[4] = 0x03; cmd[5] = 0x00; // write reg opcode
    cmd[6] = static_cast<uint8_t>(reqTag & 0xFF);
    cmd[7] = static_cast<uint8_t>((reqTag >> 8) & 0xFF);
    cmd[8] = static_cast<uint8_t>(reg & 0xFF);
    cmd[9] = static_cast<uint8_t>((reg >> 8) & 0xFF);
    cmd[10] = static_cast<uint8_t>(value & 0xFF);
    cmd[11] = static_cast<uint8_t>((value >> 8) & 0xFF);

    usbdevfs_ctrltransfer out{};
    out.bRequestType = 0x40;
    out.bRequest = 0x00;
    out.wValue = 0x0000;
    out.wIndex = 0x0000;
    out.wLength = sizeof(cmd);
    out.timeout = 450;
    out.data = cmd;
    int rc = ioctl(fd, USBDEVFS_CONTROL, &out);
    if (rc < 0) {
        int outErr = errno;
        g_statRegErrors.fetch_add(1);
        char buf[160];
        std::snprintf(buf, sizeof(buf), "REG 0x%04x<=0x%04x OUT FAIL rc=%d errno=%d", reg, value, rc, outErr);
        LOGE("%s", buf);
        appendInitLog(buf);
        return rc;
    }

    // Sesuai libfreenect send_cmd: poll control-in 0xC0 selama actual_len == 0 atau == 512
    uint8_t ack[512]{};
    int inRc = -1;
    int inErrno = 0;
    int tries = 0;
    for (int attempt = 0; attempt < 12; ++attempt) {
        usbdevfs_ctrltransfer in{};
        in.bRequestType = 0xC0;
        in.bRequest = 0x00;
        in.wValue = 0x0000;
        in.wIndex = 0x0000;
        in.wLength = sizeof(ack);
        in.timeout = 250;
        in.data = ack;
        inRc = ioctl(fd, USBDEVFS_CONTROL, &in);
        inErrno = (inRc < 0) ? errno : 0;
        tries++;
        if (inRc == 0 || inRc == 512 || (inRc < 0 && (inErrno == EAGAIN || inErrno == ETIMEDOUT))) {
            usleep(2000);
            continue;
        }
        break;
    }

    bool validRb = (inRc >= 4 && ack[0] == 0x52 && ack[1] == 0x42);
    uint16_t ackTag = (inRc >= 8) ? (static_cast<uint16_t>(ack[6]) | (static_cast<uint16_t>(ack[7]) << 8)) : 0;
    uint16_t ackStatus = (inRc >= 10) ? (static_cast<uint16_t>(ack[8]) | (static_cast<uint16_t>(ack[9]) << 8)) : 0xFFFF;
    bool ok = validRb && (ackStatus == 0);

    if (!ok) {
        g_statRegErrors.fetch_add(1);
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "REG 0x%04x<=0x%04x BAD ACK in=%d hdr=0x%02x%02x tag=%u/%u st=%u tries=%d errno=%d",
                      reg, value, inRc, ack[0], ack[1], ackTag, reqTag, ackStatus, tries, inErrno);
        LOGE("%s", buf);
        appendInitLog(buf);
        return -1;
    }

    if (logToInit) {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "REG 0x%04x<=0x%04x OK RB in=%d tag=%u st=%u try=%d",
                      reg, value, inRc, ackTag, ackStatus, tries);
        LOGI("%s", buf);
        appendInitLog(buf);
    }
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

    g_lastValidPktMs = nowMs();
    uint8_t flag = data[3];
    uint8_t nibble = flag & 0x0F;
    uint8_t seq = data[5];
    g_lastFlagSeen = static_cast<int>(flag);
    g_lastPktLenSeen = len;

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
        // Start of Frame (SOF) — bersihkan buffer kerja agar tidak pernah mencampur garis frame lama
        std::memset(workBuf, 0, capacity);
        st.synced = true;
        st.writePos = 0;
        st.receivedPkts = 1;
        st.expectedSeq = static_cast<uint8_t>(seq + 1);
        st.stride = (plen > 0) ? plen : defaultStride;
    } else {
        if (!st.synced) return;
        uint8_t delta = static_cast<uint8_t>(seq - st.expectedSeq);
        if (delta > 0) {
            int stride = (st.stride > 0) ? st.stride : defaultStride;
            if (delta <= 64) {
                st.writePos += static_cast<int>(delta) * stride;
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
        // P1: Validasi frame ketat (min 220 paket Depth dari 240, min 150 paket IR dari 164)
        int minPkts = isDepth ? 220 : 150;
        int minBytes = isDepth ? 380000 : 280000;
        bool validFrame = (st.receivedPkts >= minPkts && st.writePos >= minBytes);
        st.synced = false;

        if (validFrame) {
            {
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
            }
            if (g_mode == 2 && ((g_tdmPhase == 0 && isDepth) || (g_tdmPhase == 1 && !isDepth))) {
                g_tdmGotFrame = true;
            }
        } else {
            g_cntDropped++;
        }
    }
}

struct UrbSlot {
    usbdevfs_urb* urb = nullptr;
    uint8_t* buf = nullptr;
    int pktSize = 1920;
    int pktsPerUrb = 8;
    bool inFlight = false;
};

static void usbIsoThreadMain() {
    // Prioritas tinggi agar penjadwal Android tidak menunda pembacaan microframe USB OTG
    setpriority(PRIO_PROCESS, 0, -19);

    std::vector<UrbSlot> slots;
    int inFlightCount = 0;
    g_depthAsm.reset();
    g_irAsm.reset();
    g_cntDepthFrames = 0;
    g_cntIrFrames = 0;
    g_cntDepthPkts = 0;
    g_cntIrPkts = 0;
    g_cntDropped = 0;
    g_cntIsoErrors = 0;
    g_lastFlagSeen = 0;
    g_lastPktLenSeen = 0;
    g_tdmGotFrame = false;
    g_lastValidPktMs = nowMs();

    auto submitIsoEp = [&](uint8_t epAddr, int pktSize) {
        int clampedPkt = std::max(1920, std::min(3072, pktSize));
        int pktsPerUrb = std::max(4, std::min(8, 16384 / clampedPkt)); // <= 16 KB
        for (int i = 0; i < NUM_URBS_PER_EP; ++i) {
            size_t urbSz = sizeof(usbdevfs_urb) + pktsPerUrb * sizeof(usbdevfs_iso_packet_desc);
            auto* urb = static_cast<usbdevfs_urb*>(std::calloc(1, urbSz));
            auto* buf = static_cast<uint8_t*>(std::malloc(clampedPkt * pktsPerUrb));
            urb->type = USBDEVFS_URB_TYPE_ISO;
            urb->flags = USBDEVFS_URB_ISO_ASAP;
            urb->endpoint = epAddr;
            urb->buffer = buf;
            urb->buffer_length = clampedPkt * pktsPerUrb;
            urb->number_of_packets = pktsPerUrb;
            for (int p = 0; p < pktsPerUrb; ++p) {
                urb->iso_frame_desc[p].length = clampedPkt;
            }
            if (ioctl(g_fd, USBDEVFS_SUBMITURB, urb) == 0) {
                slots.push_back(UrbSlot{urb, buf, clampedPkt, pktsPerUrb, true});
                inFlightCount++;
            } else {
                std::free(buf);
                std::free(urb);
            }
        }
    };

    if (g_mode == 0 || g_mode == 2) submitIsoEp(g_epDepth, g_pktDepth);
    if (g_mode == 1 || g_mode == 2) submitIsoEp(g_epIr, g_pktIr);
    g_statActiveUrbs.store(inFlightCount);

    auto markReaped = [&](usbdevfs_urb* reapedUrb) {
        for (auto& s : slots) {
            if (s.urb == reapedUrb) {
                if (s.inFlight) {
                    s.inFlight = false;
                    inFlightCount--;
                }
                return &s;
            }
        }
        return static_cast<UrbSlot*>(nullptr);
    };

    auto lastStatTick = std::chrono::steady_clock::now();
    auto tdmPhaseTick = std::chrono::steady_clock::now();
    long long lastRecoveryMs = nowMs();

    while (g_running.load()) {
        pollfd pfd{g_fd, POLLOUT, 0};
        int pr = poll(&pfd, 1, 20);
        if (pr > 0) {
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
            usbdevfs_urb* completed = nullptr;
            while (ioctl(g_fd, USBDEVFS_REAPURBNDELAY, &completed) == 0 && completed) {
                UrbSlot* slot = markReaped(completed);
                int slotPktSize = slot ? slot->pktSize : 1920;
                bool isDepth = (completed->endpoint == g_epDepth);
                auto* base = static_cast<uint8_t*>(completed->buffer);
                for (int p = 0; p < completed->number_of_packets; ++p) {
                    const auto& desc = completed->iso_frame_desc[p];
                    if (desc.status != 0) {
                        g_cntIsoErrors++;
                    }
                    if (desc.actual_length > 12 && desc.actual_length <= static_cast<unsigned int>(slotPktSize)) {
                        processIsoPacket(base + p * slotPktSize, static_cast<int>(desc.actual_length), isDepth);
                    }
                    completed->iso_frame_desc[p].length = slotPktSize;
                    completed->iso_frame_desc[p].actual_length = 0;
                    completed->iso_frame_desc[p].status = 0;
                }
                if (g_running.load() && slot) {
                    completed->flags = USBDEVFS_URB_ISO_ASAP;
                    if (ioctl(g_fd, USBDEVFS_SUBMITURB, completed) == 0) {
                        slot->inFlight = true;
                        inFlightCount++;
                    }
                }
            }
        }

        auto now = std::chrono::steady_clock::now();
        long long tNow = nowMs();

        // P2: Watchdog auto-recovery jika 0 paket valid masuk selama >= 2.5 detik
        if (tNow - g_lastValidPktMs >= 2500 && tNow - lastRecoveryMs >= 2500) {
            lastRecoveryMs = tNow;
            int recNum = g_statRecoveries.fetch_add(1) + 1;
            bool logRec = (recNum <= 2);
            LOGI("Watchdog #%d: 0 paket dalam 2.5s — reset stream PS1080...", recNum);
            if (logRec) appendInitLog("Watchdog: 0 paket 2.5s -> reset stream");
            ps1080WriteReg(g_fd, 0x0005, 0x0000, logRec);
            ps1080WriteReg(g_fd, 0x0006, 0x0000, logRec);
            usleep(50000);
            g_depthAsm.reset();
            g_irAsm.reset();
            if (g_mode == 0 || (g_mode == 2 && g_tdmPhase == 0)) {
                ps1080WriteReg(g_fd, 0x0006, 0x0002, logRec);
                ps1080WriteReg(g_fd, 0x0017, 0x0000, logRec);
            } else {
                ps1080WriteReg(g_fd, 0x0005, 0x0003, logRec);
                ps1080WriteReg(g_fd, 0x0047, 0x0000, logRec);
            }
            tdmPhaseTick = now;
        }

        // TDM Dual Depth + IR: beri waktu cukup (hingga 750ms) agar frame utuh (220/150 paket) selesai sebelum switch
        if (g_mode == 2 && g_running.load()) {
            auto phaseMs = std::chrono::duration_cast<std::chrono::milliseconds>(now - tdmPhaseTick).count();
            if (g_tdmGotFrame || phaseMs >= 750) {
                if (g_tdmPhase == 0) {
                    ps1080WriteReg(g_fd, 0x0006, 0x0000, false); // Depth OFF
                    usleep(15000);
                    ps1080WriteReg(g_fd, 0x0005, 0x0003, false); // IR ON
                    ps1080WriteReg(g_fd, 0x0047, 0x0000, false);
                    g_irAsm.reset();
                    g_tdmPhase = 1;
                } else {
                    ps1080WriteReg(g_fd, 0x0005, 0x0000, false); // IR OFF
                    usleep(15000);
                    ps1080WriteReg(g_fd, 0x0006, 0x0002, false); // Depth ON
                    ps1080WriteReg(g_fd, 0x0017, 0x0000, false);
                    g_depthAsm.reset();
                    g_tdmPhase = 0;
                }
                g_tdmGotFrame = false;
                tdmPhaseTick = now;
            }
        }

        if (std::chrono::duration_cast<std::chrono::milliseconds>(now - lastStatTick).count() >= 1000) {
            lastStatTick = now;
            g_statDepthFps.store(g_cntDepthFrames);
            g_statIrFps.store(g_cntIrFrames);
            g_statDepthPkt.store(g_cntDepthPkts);
            g_statIrPkt.store(g_cntIrPkts);
            g_statDroppedFrames.store(g_cntDropped);
            g_statIsoErrors.store(g_cntIsoErrors);
            g_statLastFlag.store(g_lastFlagSeen);
            g_statLastPktLen.store(g_lastPktLenSeen);
            g_statActiveUrbs.store(inFlightCount);

            // P2: Log g_statIsoErrors & g_statDroppedFrames per detik
            LOGI("Stats 1s: dFps=%d(%dp) iFps=%d(%dp) drop=%d isoErr=%d regErr=%d rec=%d pktLen=%d urbs=%d fl=0x%02x",
                 g_cntDepthFrames, g_cntDepthPkts, g_cntIrFrames, g_cntIrPkts,
                 g_cntDropped, g_cntIsoErrors, g_statRegErrors.load(), g_statRecoveries.load(),
                 g_lastPktLenSeen, inFlightCount, g_lastFlagSeen);

            g_cntDepthFrames = 0;
            g_cntIrFrames = 0;
            g_cntDepthPkts = 0;
            g_cntIrPkts = 0;
            g_cntDropped = 0;
            g_cntIsoErrors = 0;
        }
    }

    // P0: Drain URB lengkap sampai semua inFlight tereap (atau timeout 2 detik)
    for (auto& s : slots) {
        if (s.inFlight) {
            ioctl(g_fd, USBDEVFS_DISCARDURB, s.urb);
        }
    }
    auto drainStart = std::chrono::steady_clock::now();
    usbdevfs_urb* reaped = nullptr;
    bool deviceGone = false;
    while (inFlightCount > 0) {
        int rc = ioctl(g_fd, USBDEVFS_REAPURBNDELAY, &reaped);
        if (rc == 0 && reaped) {
            markReaped(reaped);
            continue;
        }
        int err = errno;
        if (rc < 0 && (err == ENODEV || err == EBADF)) {
            deviceGone = true;
            break;
        }
        if (std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - drainStart).count() >= 2000) {
            LOGE("URB drain timeout (sisa %d URB)", inFlightCount);
            break;
        }
        usleep(1000);
    }
    for (auto& s : slots) {
        if (!s.inFlight || deviceGone) {
            std::free(s.urb);
            std::free(s.buf);
        }
    }
    g_statActiveUrbs.store(0);
}

extern "C" JNIEXPORT jint JNICALL
Java_com_kinectviewer_otg_MainActivity_nativeStartKinect(
        JNIEnv* /*env*/, jobject /*thiz*/,
        jint fd, jint mode, jint altSetting,
        jint epDepthAddr, jint epDepthPktSize,
        jint epIrAddr, jint epIrPktSize,
        jboolean javaAltSelected) {
    if (g_running.load()) {
        g_running.store(false);
        if (g_usbThread.joinable()) g_usbThread.join();
    } else if (g_usbThread.joinable()) {
        g_usbThread.join();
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
    g_epDepth = static_cast<uint8_t>(epDepthAddr > 0 ? epDepthAddr : 0x82);
    g_epIr = static_cast<uint8_t>(epIrAddr > 0 ? epIrAddr : 0x81);
    g_pktDepth = std::max(1920, static_cast<int>(epDepthPktSize));
    g_pktIr = std::max(1920, static_cast<int>(epIrPktSize));
    g_statRegErrors.store(0);
    g_statRecoveries.store(0);
    clearInitLog();

    unsigned int targetAlt = static_cast<unsigned int>(altSetting > 0 ? altSetting : 1);
    int preErr = 0;
    int altPre = usbGetInterface(g_fd, 0, &preErr);
    {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "INIT fd=%d mode=%d targetAlt=%u javaAlt=%d GET_IF(pre)=%d(e=%d)",
                      fd, mode, targetAlt, javaAltSelected ? 1 : 0, altPre, preErr);
        LOGI("%s", buf);
        appendInitLog(buf);
    }

    if (!javaAltSelected || altPre != static_cast<int>(targetAlt)) {
        usbdevfs_setinterface setIf{0, targetAlt};
        int setRc = ioctl(g_fd, USBDEVFS_SETINTERFACE, &setIf);
        int setErr = (setRc < 0) ? errno : 0;
        int postErr = 0;
        int altPost = usbGetInterface(g_fd, 0, &postErr);
        g_statVerifiedAlt.store(altPost);
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "USBDEVFS_SETINTERFACE(0,%u) rc=%d(e=%d) -> GET_IF(post)=%d(e=%d)",
                      targetAlt, setRc, setErr, altPost, postErr);
        if (setRc < 0) LOGE("%s", buf); else LOGI("%s", buf);
        appendInitLog(buf);
    } else {
        g_statVerifiedAlt.store(altPre);
    }

    // Jeda wajib 100ms setelah SETINTERFACE sebelum menulis register PS1080 pertama
    usleep(100000);
    appendInitLog("Delay 100ms pasca-SETINTERFACE selesai");

    // Uji baca register non-destruktif untuk verifikasi jalur kontrol 0x40/0xC0 'RB'
    uint16_t probeVal = 0;
    ps1080ReadReg(g_fd, 0x0005, &probeVal);

    // Matikan kedua stream terlebih dahulu dan tunggu 50ms sebelum konfigurasi register baru
    ps1080WriteReg(g_fd, 0x0005, 0x0000);
    ps1080WriteReg(g_fd, 0x0006, 0x0000);
    usleep(50000);

    if (g_mode == 0 || g_mode == 2) {
        ps1080WriteReg(g_fd, 0x0105, 0x0000); // Mirror Depth off
        ps1080WriteReg(g_fd, 0x0006, 0x0000); // Pastikan Depth OFF
        ps1080WriteReg(g_fd, 0x0012, 0x0003); // 11-bit packed depth
        ps1080WriteReg(g_fd, 0x0013, 0x0001); // 640x480
        ps1080WriteReg(g_fd, 0x0014, 0x001E); // 30 fps
        ps1080WriteReg(g_fd, 0x0015, 0x0000);
        ps1080WriteReg(g_fd, 0x0016, 0x0000);
    }

    if (g_mode == 1 || g_mode == 2) {
        ps1080WriteReg(g_fd, 0x0106, 0x0000); // Mirror IR off
        ps1080WriteReg(g_fd, 0x0005, 0x0000); // Pastikan Video/IR OFF
        ps1080WriteReg(g_fd, 0x000C, 0x0000); // Format 8-bit raw/Bayer
        ps1080WriteReg(g_fd, 0x000D, 0x0001); // Resolusi 640x488
        ps1080WriteReg(g_fd, 0x000E, 0x001E); // 30 fps
        ps1080WriteReg(g_fd, 0x0019, 0x0000); // IR 8-bit
    }

    if (g_mode == 0 || g_mode == 2) {
        g_tdmPhase = 0;
        ps1080WriteReg(g_fd, 0x0006, 0x0002); // Depth ON -> nyalakan proyektor laser IR
        ps1080WriteReg(g_fd, 0x0017, 0x0000); // Finalisasi stream Depth (wajib sesudah 0x0006<=2)
    } else if (g_mode == 1) {
        g_tdmPhase = 1;
        ps1080WriteReg(g_fd, 0x0005, 0x0003); // Video/IR Stream ON
        ps1080WriteReg(g_fd, 0x0047, 0x0000); // Finalisasi CMOS Video/IR (sesuai libfreenect)
    }

    // Jeda 50ms agar firmware menyalakan CMOS/endpoint sebelum pembacaan URB dimulai
    usleep(50000);
    appendInitLog("Stream ON + jeda 50ms selesai, mulai thread URB ISO");

    g_running.store(true);
    g_usbThread = std::thread(usbIsoThreadMain);
    LOGI("Kinect OTG dimulai FD=%d mode=%d EP_D=0x%02x(%dB) EP_IR=0x%02x(%dB)", fd, mode, g_epDepth, g_pktDepth, g_epIr, g_pktIr);
    return 0;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_kinectviewer_otg_MainActivity_nativePollFrames(
        JNIEnv* env, jobject /*thiz*/, jobject depthBuf, jobject irBuf,
        jboolean allowDepth, jboolean allowIr) {
    bool copyDepth = false;
    bool copyIr = false;
    {
        std::lock_guard<std::mutex> lock(g_frameMutex);
        if (allowDepth && g_depthReady && (g_mode == 0 || g_mode == 2)) {
            std::memcpy(g_depthScratch, g_depthReadyBuf, DEPTH_PACKED_SIZE);
            g_depthReady = false;
            copyDepth = true;
        }
        if (allowIr && g_irReady && (g_mode == 1 || g_mode == 2)) {
            std::memcpy(g_irScratch, g_irReadyBuf, PIXELS);
            g_irReady = false;
            copyIr = true;
        }
    }

    int flags = 0;
    if (copyDepth) {
        auto* out = static_cast<uint8_t*>(env->GetDirectBufferAddress(depthBuf));
        if (out) {
            unpackDepth11Bit(g_depthScratch, g_depthUnpacked);
            renderDepthRgba(g_depthUnpacked, out);
            flags |= 1;
        }
    }
    if (copyIr) {
        auto* out = static_cast<uint8_t*>(env->GetDirectBufferAddress(irBuf));
        if (out) {
            for (int i = 0; i < PIXELS; ++i) {
                uint8_t v = g_irScratch[i];
                out[i * 4 + 0] = v;
                out[i * 4 + 1] = v;
                out[i * 4 + 2] = v;
                out[i * 4 + 3] = 255;
            }
            flags |= 2;
        }
    }
    return flags;
}

extern "C" JNIEXPORT void JNICALL
Java_com_kinectviewer_otg_MainActivity_nativeGetStats(
        JNIEnv* env, jobject /*thiz*/, jintArray outArr) {
    if (!outArr || env->GetArrayLength(outArr) < 12) return;
    jint vals[12] = {
        g_statDepthFps.load(),
        g_statIrFps.load(),
        g_statDepthPkt.load(),
        g_statIrPkt.load(),
        g_statDroppedFrames.load(),
        g_statIsoErrors.load(),
        g_statLastFlag.load(),
        g_statActiveUrbs.load(),
        g_statRegErrors.load(),
        g_statLastPktLen.load(),
        g_statRecoveries.load(),
        g_statVerifiedAlt.load()
    };
    env->SetIntArrayRegion(outArr, 0, 12, vals);
}

extern "C" JNIEXPORT jstring JNICALL
Java_com_kinectviewer_otg_MainActivity_nativeGetInitLog(
        JNIEnv* env, jobject /*thiz*/) {
    std::lock_guard<std::mutex> lock(g_logMutex);
    return env->NewStringUTF(g_initLog.c_str());
}

extern "C" JNIEXPORT void JNICALL
Java_com_kinectviewer_otg_MainActivity_nativeStopKinect(
        JNIEnv* /*env*/, jobject /*thiz*/) {
    g_running.store(false);
    if (g_usbThread.joinable()) g_usbThread.join();
    if (g_fd >= 0) {
        ps1080WriteReg(g_fd, 0x0005, 0x0000, false);
        ps1080WriteReg(g_fd, 0x0006, 0x0000, false);
        usleep(50000);
        g_fd = -1;
    }
    LOGI("Kinect OTG dihentikan.");
}
