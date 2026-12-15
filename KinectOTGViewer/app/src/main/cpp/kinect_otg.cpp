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
static constexpr int DEPTH_PACKED_SIZE = 422400; // 640*480*11/8
static constexpr int NUM_URBS_PER_EP = 24;

struct StreamAssembly {
    bool synced = false;
    uint8_t sofSeq = 0;
    uint8_t expectedSeq = 0;
    int maxPktIdx = 0;
    int writePos = 0;
    int stride = 1748;
    int receivedPkts = 0;
    int okPkts = 0;
    int salvPkts = 0;
    int minOkLen = 0;
    int maxOkLen = 0;
    int sofLen = 0;
    int midLen = 0;
    int eofLen = 0;
    int deltaCount = 0;
    bool corrupt = false;
    bool hasLastEof = false;
    bool hasRealSof = false;
    uint8_t nextSofSeq = 0;
    long long lastEofMs = 0;
    long long sofMs = 0;

    void reset() {
        synced = false;
        sofSeq = 0;
        expectedSeq = 0;
        maxPktIdx = 0;
        writePos = 0;
        stride = 1748;
        receivedPkts = 0;
        okPkts = 0;
        salvPkts = 0;
        minOkLen = 0;
        maxOkLen = 0;
        sofLen = 0;
        midLen = 0;
        eofLen = 0;
        deltaCount = 0;
        corrupt = false;
        hasLastEof = false;
        hasRealSof = false;
        nextSofSeq = 0;
        lastEofMs = 0;
        sofMs = 0;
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
static uint32_t g_depthRgbaLut[2048];
static uint8_t g_depthWork[DEPTH_PACKED_SIZE];
static uint8_t g_depthHoldBuf[DEPTH_PACKED_SIZE];
static uint16_t g_depthWorkStart[256];
static uint16_t g_depthWorkEnd[256];
static uint16_t g_depthReadyStart[256];
static uint16_t g_depthReadyEnd[256];
static uint16_t g_depthScratchStart[256];
static uint16_t g_depthScratchEnd[256];
static int g_depthReadyStride = 1748;
static int g_depthScratchStride = 1748;
static bool g_hasDepthBase = false;
static uint8_t g_irWork[IR_RAW_SIZE];
static StreamAssembly g_depthAsm;
static StreamAssembly g_irAsm;

static uint8_t g_depthReadyBuf[DEPTH_PACKED_SIZE];
static uint8_t g_irReadyBuf[PIXELS];
static uint8_t g_depthScratch[DEPTH_PACKED_SIZE];
static uint8_t g_irScratch[PIXELS];
static uint16_t g_depthUnpacked[PIXELS];
static uint8_t g_depthFreshMask[PIXELS];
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
static int g_diagPktLogs = 0;
static int g_diagOkPktLogs = 0;
static int g_diagErrRbLogs = 0;
static int g_diagFrameLogs = 0;
static int g_diagStatLogs = 0;
static int g_totalDepthFrames = 0;
static bool g_wantMidDiag = false;
static int g_errDiagRb0 = 0;
static int g_errDiagRb4 = 0;
static int g_errDiagRbOther = 0;
static int g_errDiagOkNoRb = 0;
static int g_errDiagZero = 0;
static int g_errDiagOther = 0;
static int g_errDiagNoRb800 = 0;
static bool g_errDiagPrinted = false;
static int g_slotBandSum[6]{};
static int g_slotOkSum[6]{};
static int g_slotDiagFrames = 0;
static int g_slotSofCount = 0;
static int g_slotRsnCount = 0;
static int g_n800Matched = 0;
static int g_n800BandSum[6]{};
static int g_eofSpanHist[4]{};
static int g_m800Logs = 0;
static int g_m800960Logs = 0;
static int g_diagOthLogs = 0;
static int g_slotMapState = 0;
static int g_slotMapCount = 0;
static char g_slotMapBuf[240]{};
static int g_slotMapPos = 0;
static bool g_slotDiagPrinted = false;
static bool g_bandRawPrinted = false;
static int g_eofDiagLogs = 0;

static long long nowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()
    ).count();
}

static void initDepthLut() {
    for (int i = 0; i < 2048; ++i) {
        uint16_t mm = 0;
        if (i > 0 && i < 2047) {
            double meters = 0.1236 * std::tan(static_cast<double>(i) / 2842.5 + 1.1863);
            int mmInt = static_cast<int>(meters * 1000.0);
            mm = (mmInt > 0 && mmInt < 65535) ? static_cast<uint16_t>(mmInt) : 0;
        }
        g_depthMmLut[i] = mm;
        if (mm < 420 || mm > 7500) {
            g_depthRgbaLut[i] = 7u | (9u << 8) | (14u << 16) | (0xFFu << 24);
        } else if (mm > 4800) {
            float farT = 1.0f - static_cast<float>(mm - 4800) / 2700.0f;
            uint32_t b = static_cast<uint32_t>(70.0f + farT * 160.0f);
            uint32_t g = static_cast<uint32_t>(15.0f + farT * 30.0f);
            g_depthRgbaLut[i] = 10u | (g << 8) | (b << 16) | (0xFFu << 24);
        } else {
            float t = 1.0f - static_cast<float>(mm - 420) / 4380.0f;
            uint32_t r = static_cast<uint32_t>(std::min(255.0f, std::max(0.0f, t * 255.0f)));
            uint32_t g = static_cast<uint32_t>(std::min(255.0f, std::max(0.0f, (1.0f - std::abs(t - 0.5f) * 2.0f) * 240.0f)));
            uint32_t b = static_cast<uint32_t>(std::min(255.0f, std::max(0.0f, (1.0f - t) * 230.0f)));
            g_depthRgbaLut[i] = r | (g << 8) | (b << 16) | (0xFFu << 24);
        }
    }
}

static void flushEp0In(int fd) {
    uint8_t dummy[512]{};
    usbdevfs_ctrltransfer in{};
    in.bRequestType = 0xC0;
    in.bRequest = 0x00;
    in.wValue = 0x0000;
    in.wIndex = 0x0000;
    in.wLength = sizeof(dummy);
    in.timeout = 150;
    in.data = dummy;
    ioctl(fd, USBDEVFS_CONTROL, &in);
}

static int ps1080WriteReg(int fd, uint16_t reg, uint16_t value, bool logToInit = true, int* outErrno = nullptr) {
    if (outErrno) *outErrno = 0;
    int lastErr = 0;

    for (int cmdTry = 0; cmdTry < 3; ++cmdTry) {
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
        out.timeout = 600;
        out.data = cmd;
        int rc = ioctl(fd, USBDEVFS_CONTROL, &out);
        int outErr = (rc < 0) ? errno : 0;

        if (rc < 0) {
            lastErr = outErr;
            if (outErr == ENODEV || outErr == EBADF || outErr == ESHUTDOWN) {
                if (outErrno) *outErrno = outErr;
                g_statRegErrors.fetch_add(1);
                char buf[160];
                std::snprintf(buf, sizeof(buf), "REG 0x%04x<=0x%04x OUT DEV GONE rc=%d errno=%d", reg, value, rc, outErr);
                LOGE("%s", buf);
                if (logToInit) appendInitLog(buf);
                return rc;
            }
            if (outErr == ETIMEDOUT && cmdTry == 0) {
                flushEp0In(fd);
                usleep(45000);
                continue;
            }
            if (cmdTry < 2 && (outErr == EPROTO || outErr == EAGAIN)) {
                usleep(45000);
                continue;
            }
            if (outErrno) *outErrno = outErr;
            g_statRegErrors.fetch_add(1);
            char buf[160];
            std::snprintf(buf, sizeof(buf), "REG 0x%04x<=0x%04x OUT FAIL rc=%d errno=%d (try=%d)", reg, value, rc, outErr, cmdTry + 1);
            LOGE("%s", buf);
            if (logToInit) appendInitLog(buf);
            return rc;
        }

        // Sesuai libfreenect send_cmd: poll control-in 0xC0 selama actual_len == 0/512 atau glitch OTG (EPROTO/EAGAIN/ETIMEDOUT)
        uint8_t ack[512]{};
        int inRc = -1;
        int inErrno = 0;
        int tries = 0;
        for (int attempt = 0; attempt < 16; ++attempt) {
            usbdevfs_ctrltransfer in{};
            in.bRequestType = 0xC0;
            in.bRequest = 0x00;
            in.wValue = 0x0000;
            in.wIndex = 0x0000;
            in.wLength = sizeof(ack);
            in.timeout = 500;
            in.data = ack;
            inRc = ioctl(fd, USBDEVFS_CONTROL, &in);
            inErrno = (inRc < 0) ? errno : 0;
            tries++;
            if (inRc == 0 || inRc == 512) {
                usleep(3000);
                continue;
            }
            if (inRc < 0) {
                if (inErrno == ENODEV || inErrno == EBADF || inErrno == ESHUTDOWN) {
                    break;
                }
                if (inErrno == EAGAIN || inErrno == ETIMEDOUT || inErrno == EPROTO) {
                    usleep(inErrno == EPROTO ? 12000 : 4000);
                    continue;
                }
                break;
            }
            if (inRc >= 8 && ack[0] == 0x52 && ack[1] == 0x42) {
                uint16_t seenTag = static_cast<uint16_t>(ack[6]) | (static_cast<uint16_t>(ack[7]) << 8);
                if (seenTag != reqTag && seenTag < reqTag && attempt < 12) {
                    usleep(2000);
                    continue;
                }
            }
            break;
        }

        bool validRb = (inRc >= 4 && ack[0] == 0x52 && ack[1] == 0x42);
        uint16_t ackTag = (inRc >= 8) ? (static_cast<uint16_t>(ack[6]) | (static_cast<uint16_t>(ack[7]) << 8)) : 0;
        uint16_t ackStatus = (inRc >= 10) ? (static_cast<uint16_t>(ack[8]) | (static_cast<uint16_t>(ack[9]) << 8)) : 0xFFFF;
        bool ok = validRb && (ackStatus == 0);

        if (ok) {
            if (logToInit) {
                char buf[160];
                std::snprintf(buf, sizeof(buf),
                              "REG 0x%04x<=0x%04x OK RB in=%d tag=%u st=%u try=%d(c=%d)",
                              reg, value, inRc, ackTag, ackStatus, tries, cmdTry + 1);
                LOGI("%s", buf);
                appendInitLog(buf);
            }
            // Jeda wajib 25ms antar perintah kontrol agar PS1080 & USB OTG Android stabil saat switch mode
            usleep(25000);
            return 0;
        }

        lastErr = inErrno;
        if (inErrno == ENODEV || inErrno == EBADF || inErrno == ESHUTDOWN) {
            if (outErrno) *outErrno = inErrno;
            g_statRegErrors.fetch_add(1);
            return -1;
        }
        if (cmdTry < 2) {
            usleep(50000);
            continue;
        }

        if (outErrno && inErrno != 0) *outErrno = inErrno;
        g_statRegErrors.fetch_add(1);
        char buf[192];
        std::snprintf(buf, sizeof(buf),
                      "REG 0x%04x<=0x%04x BAD ACK in=%d hdr=0x%02x%02x tag=%u/%u st=%u tries=%d errno=%d",
                      reg, value, inRc, ack[0], ack[1], ackTag, reqTag, ackStatus, tries, inErrno);
        LOGE("%s", buf);
        if (logToInit) appendInitLog(buf);
        return -1;
    }

    if (outErrno) *outErrno = lastErr;
    return -1;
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

static void fillDepthGapsFromNeighbors(uint16_t* raw, const uint16_t* startBytes, const uint16_t* endBytes, int stride) {
    if (stride < 1600 || stride > 1908) stride = 1748;
    static constexpr int SPAN_BYTES[8] = {1, 1, 2, 1, 1, 2, 1, 1};
    static constexpr int STEP_BYTES[8] = {1, 1, 2, 1, 1, 2, 1, 2};
    int p0 = 0, off0 = 0;
    for (int i = 0; i < PIXELS; ++i) {
        int g = i & 7;
        int off1 = off0 + SPAN_BYTES[g];
        int p1 = p0;
        if (off1 >= stride) {
            p1++;
            off1 -= stride;
        }
        bool f = (p0 < 256 && off0 >= startBytes[p0] && off0 < endBytes[p0]) &&
                 (p1 < 256 && off1 >= startBytes[p1] && off1 < endBytes[p1]);
        g_depthFreshMask[i] = f ? 1 : 0;
        off0 += STEP_BYTES[g];
        if (off0 >= stride) {
            p0++;
            off0 -= stride;
        }
    }

    for (int i = 0; i < PIXELS; ++i) {
        uint16_t curV = raw[i] & 0x7FF;
        if (curV != 0) {
            if (curV == 2047 && !g_depthFreshMask[i]) {
                uint16_t u = 0, d = 0;
                bool hasFresh = false;
                for (int dy = 1; dy <= 4; ++dy) {
                    int off = dy * WIDTH;
                    if (u == 0 && i >= off) {
                        uint16_t v = raw[i - off] & 0x7FF;
                        if (v > 0 && v < 2047) {
                            u = v;
                            if (g_depthFreshMask[i - off]) hasFresh = true;
                        }
                    }
                    if (d == 0 && i + off < PIXELS) {
                        uint16_t v = raw[i + off] & 0x7FF;
                        if (v > 0 && v < 2047) {
                            d = v;
                            if (g_depthFreshMask[i + off]) hasFresh = true;
                        }
                    }
                    if (u != 0 && d != 0) break;
                }
                if (hasFresh && u != 0 && d != 0) {
                    raw[i] = static_cast<uint16_t>((u + d) >> 1);
                }
            }
            continue;
        }
        bool hasUp1 = (i >= WIDTH && g_depthFreshMask[i - WIDTH]);
        bool hasDn1 = (i + WIDTH < PIXELS && g_depthFreshMask[i + WIDTH]);
        if (hasUp1 && hasDn1) {
            uint16_t u = raw[i - WIDTH] & 0x7FF;
            uint16_t d = raw[i + WIDTH] & 0x7FF;
            if (u > 0 && u < 2047 && d > 0 && d < 2047) {
                raw[i] = static_cast<uint16_t>((u + d) >> 1);
            } else if (u > 0 && u < 2047) {
                raw[i] = u;
            } else {
                raw[i] = d;
            }
            continue;
        }
        if (hasUp1) {
            raw[i] = raw[i - WIDTH];
            continue;
        }
        if (hasDn1) {
            raw[i] = raw[i + WIDTH];
            continue;
        }
        uint16_t u = 0, d = 0;
        for (int dy = 2; dy <= 5; ++dy) {
            int off = dy * WIDTH;
            if (u == 0 && i >= off && g_depthFreshMask[i - off]) {
                u = raw[i - off] & 0x7FF;
            }
            if (d == 0 && i + off < PIXELS && g_depthFreshMask[i + off]) {
                d = raw[i + off] & 0x7FF;
            }
            if (u != 0 && d != 0) break;
        }
        if (u > 0 && u < 2047 && d > 0 && d < 2047) {
            raw[i] = static_cast<uint16_t>((u + d) >> 1);
        } else if (u != 0 && d != 0) {
            raw[i] = (u < 2047) ? u : d;
        }
    }

    // Pass 2: hanya jembatan celah internal (harus ada tetangga valid di atas DAN bawah <= 10 baris agar tepi bawah tidak melebar kotak)
    for (int i = 0; i < PIXELS; ++i) {
        g_depthFreshMask[i] = ((raw[i] & 0x7FF) != 0) ? 1 : 0;
    }
    for (int i = 0; i < PIXELS; ++i) {
        if (g_depthFreshMask[i]) continue;
        uint16_t upVal = 0;
        uint16_t dnVal = 0;
        for (int dy = 1; dy <= 10; ++dy) {
            int off = dy * WIDTH;
            if (upVal == 0 && i >= off && g_depthFreshMask[i - off]) {
                upVal = raw[i - off] & 0x7FF;
            }
            if (dnVal == 0 && i + off < PIXELS && g_depthFreshMask[i + off]) {
                dnVal = raw[i + off] & 0x7FF;
            }
            if (upVal != 0 && dnVal != 0) break;
        }
        if (upVal != 0 && dnVal != 0) {
            if (upVal < 2047 && dnVal < 2047) {
                raw[i] = static_cast<uint16_t>((upVal + dnVal) >> 1);
            } else {
                raw[i] = (upVal < 2047) ? upVal : dnVal;
            }
        }
    }
}

static void renderDepthRgba(const uint16_t* raw, uint8_t* rgbaOut) {
    if ((reinterpret_cast<uintptr_t>(rgbaOut) & 3u) == 0u) {
        auto* dst32 = reinterpret_cast<uint32_t*>(rgbaOut);
        for (int i = 0; i < PIXELS; ++i) {
            dst32[i] = g_depthRgbaLut[raw[i] & 0x7FF];
        }
    } else {
        for (int i = 0; i < PIXELS; ++i) {
            uint32_t c = g_depthRgbaLut[raw[i] & 0x7FF];
            int o = i * 4;
            rgbaOut[o + 0] = static_cast<uint8_t>(c & 0xFF);
            rgbaOut[o + 1] = static_cast<uint8_t>((c >> 8) & 0xFF);
            rgbaOut[o + 2] = static_cast<uint8_t>((c >> 16) & 0xFF);
            rgbaOut[o + 3] = 255;
        }
    }
}

static void processIsoPacket(const uint8_t* data, int len, bool isDepth, bool isSalvaged = false) {
    if (len <= 12) return;
    if (data[0] != 0x52 || data[1] != 0x42) return; // 'R' 'B'

    g_lastValidPktMs = nowMs();
    uint8_t flag = data[3];
    uint8_t nibble = flag & 0x0F;
    uint8_t seq = data[5];
    g_lastFlagSeen = static_cast<int>(flag);
    if (!isSalvaged) {
        g_lastPktLenSeen = len;
    }

    if (isDepth) {
        if (!isSalvaged) g_cntDepthPkts++;
        if (flag != 0x71 && flag != 0x72 && flag != 0x75) {
            if (g_diagPktLogs < 12) {
                char buf[128];
                std::snprintf(buf, sizeof(buf), "DEPTH_ODD_FLAG len=%d hdr=%02x %02x %02x %02x %02x %02x",
                              len, data[0], data[1], data[2], data[3], data[4], data[5]);
                appendInitLog(buf);
                g_diagPktLogs++;
            }
            return;
        }
    } else {
        g_cntIrPkts++;
        if (nibble != 0x01 && nibble != 0x02 && nibble != 0x05) return;
    }

    const uint8_t* payload = data + 12;
    int plen = len - 12;

    if (isDepth && !isSalvaged && g_diagOkPktLogs < 6) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "OKPKT#%d len=%d fl=0x%02x seq=%u pad=0x%02x",
                      g_diagOkPktLogs + 1, len, flag, seq, data[2]);
        appendInitLog(buf);
        g_diagOkPktLogs++;
    }

    StreamAssembly& st = isDepth ? g_depthAsm : g_irAsm;
    uint8_t* workBuf = isDepth ? g_depthWork : g_irWork;
    const int capacity = isDepth ? DEPTH_PACKED_SIZE : IR_RAW_SIZE;
    const int defaultStride = isDepth ? 1748 : 1908;

    auto commitDepthFrame = [&]() {
        if (st.hasRealSof && st.receivedPkts >= 12 && st.writePos >= 140000) {
            std::memcpy(g_depthHoldBuf, g_depthWork, DEPTH_PACKED_SIZE);
            g_hasDepthBase = true;
        }
        if (!g_slotDiagPrinted) {
            g_slotDiagFrames++;
            if (st.hasRealSof) g_slotSofCount++; else g_slotRsnCount++;
            for (int k = 0; k < 242; ++k) {
                if (g_depthWorkEnd[k] > g_depthWorkStart[k]) {
                    int b = std::min(5, k / 40);
                    g_slotBandSum[b]++;
                    if (g_depthWorkStart[k] == 0 && g_depthWorkEnd[k] >= 1700) g_slotOkSum[b]++;
                }
            }
        }
        std::lock_guard<std::mutex> lock(g_frameMutex);
        std::memcpy(g_depthReadyBuf, g_depthWork, DEPTH_PACKED_SIZE);
        std::memcpy(g_depthReadyStart, g_depthWorkStart, sizeof(g_depthWorkStart));
        std::memcpy(g_depthReadyEnd, g_depthWorkEnd, sizeof(g_depthWorkEnd));
        g_depthReadyStride = st.stride;
        g_depthReady = true;
        g_cntDepthFrames++;
        g_totalDepthFrames++;
    };

    if (nibble == 0x01) {
        if (st.synced && isDepth) {
            if (st.receivedPkts >= 10 && st.writePos >= 140000) {
                commitDepthFrame();
            } else {
                g_cntDropped++;
            }
            if (g_diagFrameLogs < 4 || g_wantMidDiag) {
                char buf[180];
                std::snprintf(buf, sizeof(buf),
                              "FRM#%d SOF_END pkts=%d(ok=%d,sv=%d) min=%d max=%d pos=%d",
                              g_diagFrameLogs + 1, st.receivedPkts, st.okPkts, st.salvPkts,
                              st.minOkLen, st.maxOkLen, st.writePos);
                appendInitLog(buf);
                g_diagFrameLogs++;
                g_wantMidDiag = false;
            }
        }
        if (isDepth) {
            std::memset(g_depthWorkStart, 0, sizeof(g_depthWorkStart));
            std::memset(g_depthWorkEnd, 0, sizeof(g_depthWorkEnd));
            if (g_hasDepthBase) {
                std::memcpy(workBuf, g_depthHoldBuf, capacity);
            } else {
                std::memset(workBuf, 0, capacity);
            }
        } else {
            std::memset(workBuf, 0, capacity);
        }
        st.synced = true;
        st.hasLastEof = false;
        st.hasRealSof = true;
        st.sofMs = nowMs();
        st.sofSeq = seq;
        st.maxPktIdx = 0;
        st.writePos = 0;
        st.receivedPkts = 1;
        st.okPkts = isSalvaged ? 0 : 1;
        st.salvPkts = isSalvaged ? 1 : 0;
        st.expectedSeq = static_cast<uint8_t>(seq + 1);
        st.sofLen = plen;
        st.midLen = 0;
        st.eofLen = 0;
        st.deltaCount = 0;
        st.minOkLen = (!isSalvaged) ? len : 0;
        st.maxOkLen = (!isSalvaged) ? len : 0;
        st.stride = (!isSalvaged && plen >= 1600 && plen <= 1908) ? plen : defaultStride;
        st.corrupt = false;

        int copy = std::min(plen, capacity);
        if (copy > 0) {
            std::memcpy(workBuf, payload, copy);
            st.writePos = copy;
            if (isDepth) {
                g_depthWorkStart[0] = 0;
                g_depthWorkEnd[0] = static_cast<uint16_t>(copy);
            }
        }
    } else {
        if (!st.synced) {
            bool recovered = false;
            if (isDepth && st.hasLastEof && (nowMs() - st.lastEofMs) <= 26) {
                int guessIdx = static_cast<int>(static_cast<uint8_t>(seq - st.nextSofSeq));
                if (guessIdx >= 1 && guessIdx <= 145) {
                    std::memset(g_depthWorkStart, 0, sizeof(g_depthWorkStart));
                    std::memset(g_depthWorkEnd, 0, sizeof(g_depthWorkEnd));
                    if (g_hasDepthBase) {
                        std::memcpy(workBuf, g_depthHoldBuf, capacity);
                    } else {
                        std::memset(workBuf, 0, capacity);
                    }
                    st.synced = true;
                    st.hasLastEof = false;
                    st.hasRealSof = false;
                    st.sofMs = st.lastEofMs;
                    st.sofSeq = st.nextSofSeq;
                    st.maxPktIdx = 0;
                    st.writePos = 0;
                    st.receivedPkts = 0;
                    st.okPkts = 0;
                    st.salvPkts = 0;
                    st.expectedSeq = seq;
                    st.sofLen = 0;
                    st.midLen = 0;
                    st.eofLen = 0;
                    st.deltaCount = 0;
                    st.minOkLen = 0;
                    st.maxOkLen = 0;
                    st.stride = (!isSalvaged && plen >= 1600 && plen <= 1908) ? plen : defaultStride;
                    st.corrupt = false;
                    recovered = true;
                }
            }
            if (!recovered) {
                if (isDepth && nibble == 0x05) {
                    st.hasLastEof = true;
                    st.nextSofSeq = static_cast<uint8_t>(seq + 1);
                    st.lastEofMs = nowMs();
                }
                return;
            }
        }
        int pktIdx = static_cast<int>(static_cast<uint8_t>(seq - st.sofSeq));
        bool frameTimedOut = (isDepth && (nowMs() - st.sofMs) > 46);
        if (frameTimedOut || pktIdx <= 0 || pktIdx > 245 || (pktIdx + 8 < st.maxPktIdx)) {
            if (isDepth && st.receivedPkts >= 10 && st.writePos >= 140000) {
                commitDepthFrame();
            } else {
                g_cntDropped++;
            }
            st.synced = false;
            st.hasLastEof = false;
            return;
        }
        if (pktIdx > st.maxPktIdx) {
            st.maxPktIdx = pktIdx;
        }
        uint8_t delta = static_cast<uint8_t>(seq - st.expectedSeq);
        if (delta > 0) st.deltaCount += static_cast<int>(delta);
        st.expectedSeq = static_cast<uint8_t>(seq + 1);
        st.receivedPkts++;
        if (isSalvaged) st.salvPkts++;
        else st.okPkts++;

        if (nibble == 0x02) {
            if (!isSalvaged) {
                if (st.midLen == 0) st.midLen = plen;
                if (st.minOkLen == 0 || len < st.minOkLen) st.minOkLen = len;
                if (len > st.maxOkLen) st.maxOkLen = len;
                if (plen >= 1600 && plen <= 1908 && st.okPkts <= 3) {
                    st.stride = plen;
                }
            }
        } else {
            st.eofLen = plen;
        }

        int targetPos = isDepth ? (pktIdx * st.stride) : st.writePos;
        if (targetPos >= 0 && targetPos < capacity) {
            int copy = std::min(plen, capacity - targetPos);
            if (copy > 0) {
                std::memcpy(workBuf + targetPos, payload, copy);
                if (isDepth && pktIdx < 256) {
                    g_depthWorkStart[pktIdx] = 0;
                    if (copy > g_depthWorkEnd[pktIdx]) {
                        g_depthWorkEnd[pktIdx] = static_cast<uint16_t>(copy);
                    }
                }
            }
            if (targetPos + plen > st.writePos) {
                st.writePos = targetPos + plen;
            }
        }
    }

    if (nibble == 0x05) {
        bool validFrame = false;
        if (isDepth) {
            validFrame = (st.receivedPkts >= 10 && st.writePos >= 140000 && st.writePos <= DEPTH_PACKED_SIZE + 2048);
            st.hasLastEof = true;
            st.nextSofSeq = static_cast<uint8_t>(seq + 1);
            st.lastEofMs = nowMs();
        } else {
            validFrame = (st.receivedPkts >= 150 && st.writePos >= 280000);
        }
        st.synced = false;

        if (isDepth) {
            int seqSpan = static_cast<int>(static_cast<uint8_t>(seq - st.sofSeq)) + 1;
            if (!g_slotDiagPrinted) {
                int spb = (seqSpan < 140) ? 0 : (seqSpan < 180 ? 1 : (seqSpan < 216 ? 2 : 3));
                g_eofSpanHist[spb]++;
            }
            if (g_eofDiagLogs < 3) {
                char ebuf[160];
                std::snprintf(ebuf, sizeof(ebuf),
                              "EOF#%d sof=%u eof=%u span=%d realSof=%d dt=%lld eofB=%d pos=%d",
                              g_eofDiagLogs + 1, st.sofSeq, seq, seqSpan, st.hasRealSof ? 1 : 0,
                              nowMs() - st.sofMs, st.eofLen, st.writePos);
                appendInitLog(ebuf);
                g_eofDiagLogs++;
            }
            if (g_diagFrameLogs < 4 || g_wantMidDiag) {
                uint16_t raw0 = ((g_depthWork[0] << 3) | (g_depthWork[1] >> 5)) & 0x7FF;
                int midByte = (DEPTH_PACKED_SIZE / 2 / 11) * 11;
                uint16_t rawC = ((g_depthWork[midByte] << 3) | (g_depthWork[midByte + 1] >> 5)) & 0x7FF;
                char buf[200];
                std::snprintf(buf, sizeof(buf),
                              "FRM#%d pkts=%d(ok=%d,sv=%d) span=%d min=%d max=%d eof=%d pos=%d ok=%d r0=%u rC=%u",
                              g_diagFrameLogs + 1, st.receivedPkts, st.okPkts, st.salvPkts, seqSpan,
                              st.minOkLen, st.maxOkLen, st.eofLen, st.writePos, validFrame ? 1 : 0, raw0, rawC);
                appendInitLog(buf);
                g_diagFrameLogs++;
                g_wantMidDiag = false;
            }
        }

        if (validFrame) {
            if (isDepth) {
                commitDepthFrame();
            } else {
                std::lock_guard<std::mutex> lock(g_frameMutex);
                std::memcpy(g_irReadyBuf, g_irWork, PIXELS);
                g_irReady = true;
                g_cntIrFrames++;
            }
        } else {
            g_cntDropped++;
        }
    }
}

static void processDepthTail800(const uint8_t* data, int len, uint8_t seq) {
    if (!g_depthAsm.synced || len <= 0) return;
    int pktIdx = static_cast<int>(static_cast<uint8_t>(seq - g_depthAsm.sofSeq));
    if (pktIdx <= 0 || pktIdx > 245 || (pktIdx + 8 < g_depthAsm.maxPktIdx)) return;
    if (pktIdx > g_depthAsm.maxPktIdx) g_depthAsm.maxPktIdx = pktIdx;
    g_depthAsm.receivedPkts++;
    g_depthAsm.salvPkts++;
    int targetPos = pktIdx * g_depthAsm.stride + 948;
    if (targetPos >= 0 && targetPos < DEPTH_PACKED_SIZE) {
        int copy = std::min(len, DEPTH_PACKED_SIZE - targetPos);
        if (copy > 0) {
            std::memcpy(g_depthWork + targetPos, data, copy);
            if (pktIdx < 256) {
                uint16_t endOff = static_cast<uint16_t>(948 + copy);
                if (g_depthWorkEnd[pktIdx] == 0) {
                    g_depthWorkStart[pktIdx] = 948;
                    g_depthWorkEnd[pktIdx] = endOff;
                } else if (endOff > g_depthWorkEnd[pktIdx]) {
                    g_depthWorkEnd[pktIdx] = endOff;
                }
            }
            if (targetPos + copy > g_depthAsm.writePos) {
                g_depthAsm.writePos = targetPos + copy;
            }
        }
    }
    if (!g_slotDiagPrinted) {
        g_n800Matched++;
        g_n800BandSum[std::min(5, pktIdx / 40)]++;
    }
}

struct Pending800 {
    long long uframe = -1;
    uint8_t data[800]{};
    bool valid = false;
};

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
    std::memset(g_depthHoldBuf, 0, sizeof(g_depthHoldBuf));
    g_hasDepthBase = false;
    g_cntDepthFrames = 0;
    g_cntIrFrames = 0;
    g_cntDepthPkts = 0;
    g_cntIrPkts = 0;
    g_cntDropped = 0;
    g_cntIsoErrors = 0;
    g_lastFlagSeen = 0;
    g_lastPktLenSeen = 0;
    g_lastValidPktMs = nowMs();
    g_diagPktLogs = 0;
    g_diagOkPktLogs = 0;
    g_diagErrRbLogs = 0;
    g_diagFrameLogs = 0;
    g_diagStatLogs = 0;
    g_totalDepthFrames = 0;
    g_wantMidDiag = false;
    g_errDiagRb0 = 0;
    g_errDiagRb4 = 0;
    g_errDiagRbOther = 0;
    g_errDiagOkNoRb = 0;
    g_errDiagZero = 0;
    g_errDiagOther = 0;
    g_errDiagNoRb800 = 0;
    g_errDiagPrinted = false;
    std::memset(g_slotBandSum, 0, sizeof(g_slotBandSum));
    std::memset(g_slotOkSum, 0, sizeof(g_slotOkSum));
    std::memset(g_n800BandSum, 0, sizeof(g_n800BandSum));
    std::memset(g_eofSpanHist, 0, sizeof(g_eofSpanHist));
    g_slotDiagFrames = 0;
    g_slotSofCount = 0;
    g_slotRsnCount = 0;
    g_n800Matched = 0;
    g_m800Logs = 0;
    g_m800960Logs = 0;
    g_diagOthLogs = 0;
    g_slotMapState = 0;
    g_slotMapCount = 0;
    g_slotMapPos = 0;
    g_slotDiagPrinted = false;
    g_bandRawPrinted = false;
    g_eofDiagLogs = 0;
    std::memset(g_depthWorkStart, 0, sizeof(g_depthWorkStart));
    std::memset(g_depthWorkEnd, 0, sizeof(g_depthWorkEnd));
    std::memset(g_depthReadyStart, 0, sizeof(g_depthReadyStart));
    std::memset(g_depthReadyEnd, 0, sizeof(g_depthReadyEnd));

    auto submitIsoEp = [&](uint8_t epAddr, int pktSize) {
        int clampedPkt = std::max(1920, std::min(3072, pktSize));
        auto tryMode = [&](int pktsPerUrb, int numUrbs) -> int {
            int okCount = 0;
            for (int i = 0; i < numUrbs; ++i) {
                size_t urbSz = sizeof(usbdevfs_urb) + pktsPerUrb * sizeof(usbdevfs_iso_packet_desc);
                auto* urb = static_cast<usbdevfs_urb*>(std::calloc(1, urbSz));
                auto* buf = static_cast<uint8_t*>(std::calloc(1, clampedPkt * pktsPerUrb));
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
                    okCount++;
                } else {
                    std::free(buf);
                    std::free(urb);
                    if (i == 0) return 0;
                    break;
                }
            }
            return okCount;
        };

        // Gunakan 8 paket/URB (15.36 KB, pas 1ms USB frame) x 16 URB = 128 slot agar pas 1 segmen ring xHCI
        int usedPkts = 8;
        int submitted = tryMode(8, NUM_URBS_PER_EP);
        char cbuf[128];
        std::snprintf(cbuf, sizeof(cbuf), "ISO_CFG pktsPerUrb=%d urbs=%d pktB=%d", usedPkts, submitted, clampedPkt);
        appendInitLog(cbuf);
    };

    // Fokus Depth 11-bit di EP 0x82
    submitIsoEp(g_epDepth, g_pktDepth);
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
    long long lastRecoveryMs = nowMs();
    long long uframeCounter = 0;
    Pending800 pending800[16]{};
    int pendingWriteIdx = 0;
    bool lastRbValid = false;
    long long lastRbUframe = 0;
    uint8_t lastRbSeq = 0;
    int lastRbLen = 0;
    int lastRbSt = 0;

    auto dispatchDepthRb = [&](const uint8_t* rbPtr, int rbLen, bool isSalv, long long curUframe, int usbSt) {
        if (rbLen > 12 && rbPtr[0] == 0x52 && rbPtr[1] == 0x42 &&
            (rbPtr[3] == 0x71 || rbPtr[3] == 0x72 || rbPtr[3] == 0x75)) {
            uint8_t curSeq = rbPtr[5];
            uint8_t curNibble = rbPtr[3] & 0x0F;
            if (curNibble != 0x01 && g_depthAsm.synced && lastRbValid) {
                long long du = curUframe - lastRbUframe;
                int ds = static_cast<int>(static_cast<uint8_t>(curSeq - lastRbSeq));
                if (du >= 2 && du <= 16) {
                    for (int idx = 0; idx < 16; ++idx) {
                        const auto& slot800 = pending800[idx];
                        if (slot800.valid && slot800.uframe > lastRbUframe && slot800.uframe < curUframe) {
                            if (g_m800Logs < 12) {
                                char mbuf[160];
                                std::snprintf(mbuf, sizeof(mbuf),
                                              "M800#%d du=%lld ds=%d off=%lld lLen=%d lSt=%d cSt=%d fl=0x%02x h=%02x%02x",
                                              g_m800Logs + 1, du, ds, slot800.uframe - lastRbUframe,
                                              lastRbLen, lastRbSt, usbSt, rbPtr[3], slot800.data[0], slot800.data[1]);
                                appendInitLog(mbuf);
                                g_m800Logs++;
                            } else if (lastRbLen == 960 && g_m800960Logs < 6) {
                                char mbuf[160];
                                std::snprintf(mbuf, sizeof(mbuf),
                                              "M800_960#%d du=%lld ds=%d off=%lld lSt=%d cSt=%d fl=0x%02x h=%02x%02x",
                                              g_m800960Logs + 1, du, ds, slot800.uframe - lastRbUframe,
                                              lastRbSt, usbSt, rbPtr[3], slot800.data[0], slot800.data[1]);
                                appendInitLog(mbuf);
                                g_m800960Logs++;
                            }
                            break;
                        }
                    }
                }
                int gap800Count = 0;
                for (int idx = 0; idx < 16; ++idx) {
                    if (pending800[idx].valid && pending800[idx].uframe > lastRbUframe && pending800[idx].uframe < curUframe) {
                        gap800Count++;
                    }
                }
                for (int idx = 0; idx < 16; ++idx) {
                    auto& slot800 = pending800[idx];
                    if (!slot800.valid || slot800.uframe <= lastRbUframe || slot800.uframe >= curUframe) continue;
                    long long off = slot800.uframe - lastRbUframe;
                    int dSeq = -1;
                    if (off == 1 && lastRbLen == 960 && du >= 2 && du <= 16) {
                        dSeq = 0;
                    } else if (ds == 2 && du >= 2 && du <= 8 && gap800Count == 1) {
                        dSeq = 1;
                    } else if (du - ds == 2 && du >= 4 && du <= 16 && off >= 3) {
                        int candidate = ds - static_cast<int>(curUframe - slot800.uframe);
                        if (candidate > 0 && candidate < ds) dSeq = candidate;
                    } else if ((du - off) == 1 && off >= 6 && (du - ds) >= 2 && (du - ds) <= 4 && ds >= 4 && ds <= 10) {
                        dSeq = ds - 1;
                    } else if (off == 3 && ((du - ds) == 4 || (du - ds) == 6) && ds >= 3 && ds <= 10) {
                        dSeq = 1;
                    } else if (ds >= 3 && ds <= 6 && du == 2LL * ds) {
                        if (off == du - 2) {
                            dSeq = ds - 1;
                        } else {
                            int candidate = ((off & 3LL) == 3LL) ? static_cast<int>(2 * (off >> 2) + 1)
                                          : (((off & 3LL) == 0LL && off > 0) ? static_cast<int>(2 * (off >> 2)) : -1);
                            if (candidate > 0 && candidate < ds) dSeq = candidate;
                        }
                    } else if (du >= 2 && du <= 8 && ds == static_cast<int>(du)) {
                        dSeq = static_cast<int>(off);
                    }
                    if (dSeq >= 0) {
                        processDepthTail800(slot800.data, 800, static_cast<uint8_t>(lastRbSeq + dSeq));
                        slot800.valid = false;
                    }
                }
            }
            for (int idx = 0; idx < 16; ++idx) {
                if (pending800[idx].valid && pending800[idx].uframe <= curUframe) {
                    pending800[idx].valid = false;
                }
            }
            processIsoPacket(rbPtr, rbLen, true, isSalv);
            if (g_depthAsm.synced) {
                lastRbValid = true;
                lastRbUframe = curUframe;
                lastRbSeq = curSeq;
                lastRbLen = rbLen;
                lastRbSt = usbSt;
            } else {
                lastRbValid = false;
            }
        }
    };

    while (g_running.load()) {
        pollfd pfd{g_fd, POLLOUT, 0};
        int pr = poll(&pfd, 1, 10);
        if (pr > 0) {
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) break;
            usbdevfs_urb* completed = nullptr;
            while (ioctl(g_fd, USBDEVFS_REAPURBNDELAY, &completed) == 0 && completed) {
                UrbSlot* slot = markReaped(completed);
                int slotPktSize = slot ? slot->pktSize : 1920;
                bool isDepth = (completed->endpoint == g_epDepth);
                auto* base = static_cast<uint8_t*>(completed->buffer);
                for (int p = 0; p < completed->number_of_packets; ++p) {
                    long long curUframe = uframeCounter++;
                    const auto& desc = completed->iso_frame_desc[p];
                    const uint8_t* pktPtr = base + p * slotPktSize;
                    if (desc.status != 0 && desc.actual_length >= 16 && pktPtr[0] == 0x52 && pktPtr[1] == 0x42 && g_diagErrRbLogs < 5) {
                        int lastNZ = 0;
                        int scanLim = std::min(slotPktSize, static_cast<int>(desc.actual_length));
                        for (int k = scanLim - 1; k >= 0; --k) {
                            if (pktPtr[k] != 0) {
                                lastNZ = k;
                                break;
                            }
                        }
                        char buf[180];
                        std::snprintf(buf, sizeof(buf),
                                      "ERRRB#%d st=%d len=%u fl=0x%02x seq=%u lastNZ=%d b960=%02x b1747=%02x",
                                      g_diagErrRbLogs + 1, static_cast<int>(desc.status), desc.actual_length,
                                      pktPtr[3], pktPtr[5], lastNZ, pktPtr[960], pktPtr[1747]);
                        appendInitLog(buf);
                        g_diagErrRbLogs++;
                    }
                    if (g_diagPktLogs < 6 && (desc.actual_length > 12 || desc.status != 0)) {
                        char buf[144];
                        if (desc.actual_length >= 8) {
                            std::snprintf(buf, sizeof(buf),
                                          "PKT#%d st=%d len=%u hdr=%02x%02x %02x %02x %02x %02x",
                                          g_diagPktLogs + 1, static_cast<int>(desc.status), desc.actual_length,
                                          pktPtr[0], pktPtr[1], pktPtr[2], pktPtr[3], pktPtr[4], pktPtr[5]);
                        } else {
                            std::snprintf(buf, sizeof(buf),
                                          "PKT#%d st=%d len=%u",
                                          g_diagPktLogs + 1, static_cast<int>(desc.status), desc.actual_length);
                        }
                        appendInitLog(buf);
                        g_diagPktLogs++;
                    }
                    if (isDepth && g_diagFrameLogs >= 2 && g_slotMapState < 2) {
                        bool isRb = (desc.actual_length >= 16 && pktPtr[0] == 0x52 && pktPtr[1] == 0x42);
                        if (g_slotMapState == 0 && isRb) {
                            g_slotMapState = 1;
                            g_slotMapCount = 0;
                            g_slotMapPos = std::snprintf(g_slotMapBuf, sizeof(g_slotMapBuf), "MAP#1");
                        }
                        if (g_slotMapState == 1) {
                            char tok[28];
                            if (desc.status == 0 && isRb) {
                                std::snprintf(tok, sizeof(tok), " K%u(%u)", pktPtr[5], desc.actual_length);
                            } else if (desc.status != 0 && isRb) {
                                std::snprintf(tok, sizeof(tok), " R%u", pktPtr[5]);
                            } else if (desc.status == 0 && desc.actual_length == 800) {
                                std::snprintf(tok, sizeof(tok), " 8:%02x%02x", pktPtr[0], pktPtr[1]);
                            } else if (desc.actual_length == 0 || (pktPtr[0] == 0 && pktPtr[1] == 0 && pktPtr[2] == 0 && pktPtr[3] == 0)) {
                                std::snprintf(tok, sizeof(tok), " Z");
                            } else {
                                std::snprintf(tok, sizeof(tok), " O(%u):%02x%02x", desc.actual_length, pktPtr[0], pktPtr[1]);
                            }
                            if (g_slotMapPos > 0 && g_slotMapPos < static_cast<int>(sizeof(g_slotMapBuf)) - 32) {
                                g_slotMapPos += std::snprintf(g_slotMapBuf + g_slotMapPos, sizeof(g_slotMapBuf) - g_slotMapPos, "%s", tok);
                            }
                            g_slotMapCount++;
                            if (g_slotMapCount == 8) {
                                appendInitLog(g_slotMapBuf);
                                g_slotMapPos = std::snprintf(g_slotMapBuf, sizeof(g_slotMapBuf), "MAP#2");
                            } else if (g_slotMapCount >= 16) {
                                appendInitLog(g_slotMapBuf);
                                g_slotMapState = 2;
                            }
                        }
                    }
                    if (desc.status != 0) {
                        g_cntIsoErrors++;
                        if (isDepth && !g_errDiagPrinted) {
                            if (desc.actual_length >= 16 && pktPtr[0] == 0x52 && pktPtr[1] == 0x42) {
                                g_errDiagRb0++;
                            } else if (desc.actual_length >= 20 && pktPtr[4] == 0x52 && pktPtr[5] == 0x42) {
                                g_errDiagRb4++;
                            } else {
                                bool foundRb = false;
                                int scanMax = std::min(slotPktSize, static_cast<int>(desc.actual_length)) - 1;
                                for (int k = 1; k < scanMax; ++k) {
                                    if (pktPtr[k] == 0x52 && pktPtr[k + 1] == 0x42) {
                                        foundRb = true;
                                        break;
                                    }
                                }
                                if (foundRb) {
                                    g_errDiagRbOther++;
                                } else if (desc.actual_length == 0 || (pktPtr[0] == 0 && pktPtr[1] == 0 && pktPtr[2] == 0 && pktPtr[3] == 0)) {
                                    g_errDiagZero++;
                                } else {
                                    g_errDiagOther++;
                                    if (g_diagOthLogs < 6) {
                                        int lastNZ = 0;
                                        int scanLim = std::min(slotPktSize, static_cast<int>(desc.actual_length));
                                        for (int k = scanLim - 1; k >= 0; --k) {
                                            if (pktPtr[k] != 0) {
                                                lastNZ = k;
                                                break;
                                            }
                                        }
                                        char obuf[180];
                                        std::snprintf(obuf, sizeof(obuf),
                                                      "OTH#%d st=%d len=%u lastNZ=%d h=%02x%02x%02x%02x b960=%02x%02x",
                                                      g_diagOthLogs + 1, static_cast<int>(desc.status), desc.actual_length,
                                                      lastNZ, pktPtr[0], pktPtr[1], pktPtr[2], pktPtr[3],
                                                      (scanLim > 961) ? pktPtr[960] : 0, (scanLim > 961) ? pktPtr[961] : 0);
                                        appendInitLog(obuf);
                                        g_diagOthLogs++;
                                    }
                                }
                            }
                        }
                        // Pulihkan transaksi USB #1 (960 B = 12 hdr + 948 payload) bila header RB valid (pad=0, unk1=0)
                        if (isDepth && desc.actual_length >= 16 &&
                            pktPtr[0] == 0x52 && pktPtr[1] == 0x42 &&
                            pktPtr[2] == 0x00 && pktPtr[4] == 0x00 &&
                            (pktPtr[3] == 0x71 || pktPtr[3] == 0x72 || pktPtr[3] == 0x75)) {
                            int nz2 = 0;
                            if (desc.actual_length >= 1760) {
                                for (int k = 960; k < 1760; k += 32) {
                                    if (pktPtr[k] != 0) nz2++;
                                }
                            }
                            int salvLen = (nz2 >= 8) ? 1760 : std::min(960, static_cast<int>(desc.actual_length));
                            dispatchDepthRb(pktPtr, salvLen, true, curUframe, static_cast<int>(desc.status));
                        } else if (isDepth && desc.actual_length >= 20 &&
                                   pktPtr[4] == 0x52 && pktPtr[5] == 0x42 &&
                                   pktPtr[6] == 0x00 && pktPtr[8] == 0x00 &&
                                   (pktPtr[7] == 0x71 || pktPtr[7] == 0x72 || pktPtr[7] == 0x75)) {
                            // Beberapa glitch OTG menyisipkan 4 byte sebelum header 'R','B'
                            int salvLen = std::min(956, static_cast<int>(desc.actual_length) - 4);
                            dispatchDepthRb(pktPtr + 4, salvLen, true, curUframe, static_cast<int>(desc.status));
                        }
                    } else if (desc.actual_length > 12 && desc.actual_length <= static_cast<unsigned int>(slotPktSize)) {
                        if (isDepth && !(pktPtr[0] == 0x52 && pktPtr[1] == 0x42)) {
                            if (!g_errDiagPrinted) g_errDiagOkNoRb++;
                            if (!g_slotDiagPrinted && desc.actual_length == 800) g_errDiagNoRb800++;
                            if (isDepth && desc.actual_length == 800) {
                                pending800[pendingWriteIdx].uframe = curUframe;
                                std::memcpy(pending800[pendingWriteIdx].data, pktPtr, 800);
                                pending800[pendingWriteIdx].valid = true;
                                pendingWriteIdx = (pendingWriteIdx + 1) & 15;
                            }
                        } else if (isDepth) {
                            dispatchDepthRb(pktPtr, static_cast<int>(desc.actual_length), false, curUframe, 0);
                        } else {
                            processIsoPacket(pktPtr, static_cast<int>(desc.actual_length), false, false);
                        }
                    }
                    completed->iso_frame_desc[p].length = slotPktSize;
                    completed->iso_frame_desc[p].actual_length = 0;
                    completed->iso_frame_desc[p].status = 0;
                }
                if (g_running.load() && slot) {
                    std::memset(completed->buffer, 0, static_cast<size_t>(completed->buffer_length));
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

        // Watchdog auto-recovery jika 0 paket valid masuk selama >= 2.5 detik
        if (tNow - g_lastValidPktMs >= 2500 && tNow - lastRecoveryMs >= 2500) {
            if (g_statRegErrors.load() >= 4 && g_statRecoveries.load() >= 1) {
                lastRecoveryMs = tNow;
            } else {
                lastRecoveryMs = tNow;
                int recNum = g_statRecoveries.fetch_add(1) + 1;
                bool logRec = (recNum <= 2);
                LOGI("Watchdog #%d: 0 paket dalam 2.5s — reset stream Depth PS1080...", recNum);
                if (logRec) appendInitLog("Watchdog: 0 paket 2.5s -> reset Depth stream");
                ps1080WriteReg(g_fd, 0x0006, 0x0000, logRec);
                usleep(50000);
                g_depthAsm.reset();
                ps1080WriteReg(g_fd, 0x0006, 0x0002, logRec);
                ps1080WriteReg(g_fd, 0x0017, 0x0000, logRec);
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

            if (g_diagStatLogs < 8) {
                char sbuf[160];
                std::snprintf(sbuf, sizeof(sbuf),
                              "STAT#%d dFps=%d pkts=%d drop=%d isoErr=%d len=%d urbs=%d fl=0x%02x",
                              g_diagStatLogs + 1, g_cntDepthFrames, g_cntDepthPkts, g_cntDropped,
                              g_cntIsoErrors, g_lastPktLenSeen, inFlightCount, g_lastFlagSeen);
                appendInitLog(sbuf);
                g_diagStatLogs++;
                if (g_diagStatLogs == 2 && !g_errDiagPrinted) {
                    char ebuf[160];
                    std::snprintf(ebuf, sizeof(ebuf),
                                  "ERR_DIAG rb0=%d rb4=%d rbOth=%d okNoRb=%d zero=%d oth=%d",
                                  g_errDiagRb0, g_errDiagRb4, g_errDiagRbOther,
                                  g_errDiagOkNoRb, g_errDiagZero, g_errDiagOther);
                    appendInitLog(ebuf);
                    g_errDiagPrinted = true;
                }
                if (g_diagStatLogs == 3 && !g_slotDiagPrinted) {
                    char bbuf[280];
                    std::snprintf(bbuf, sizeof(bbuf),
                                  "SLOT_DIAG f=%d sof=%d rsn=%d n800=%d(m=%d) sp=%d,%d,%d,%d b=%d,%d,%d,%d,%d,%d okb=%d,%d,%d,%d,%d,%d b8=%d,%d,%d,%d,%d,%d",
                                  g_slotDiagFrames, g_slotSofCount, g_slotRsnCount, g_errDiagNoRb800, g_n800Matched,
                                  g_eofSpanHist[0], g_eofSpanHist[1], g_eofSpanHist[2], g_eofSpanHist[3],
                                  g_slotBandSum[0], g_slotBandSum[1], g_slotBandSum[2],
                                  g_slotBandSum[3], g_slotBandSum[4], g_slotBandSum[5],
                                  g_slotOkSum[0], g_slotOkSum[1], g_slotOkSum[2],
                                  g_slotOkSum[3], g_slotOkSum[4], g_slotOkSum[5],
                                  g_n800BandSum[0], g_n800BandSum[1], g_n800BandSum[2],
                                  g_n800BandSum[3], g_n800BandSum[4], g_n800BandSum[5]);
                    appendInitLog(bbuf);
                    g_slotDiagPrinted = true;
                }
                if (g_diagStatLogs == 2 || g_diagStatLogs == 6) {
                    g_wantMidDiag = true;
                }
            }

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

    unsigned int targetAlt = static_cast<unsigned int>(altSetting >= 0 ? altSetting : 0);
    g_statVerifiedAlt.store(static_cast<int>(targetAlt));
    {
        char buf[160];
        std::snprintf(buf, sizeof(buf),
                      "INIT fd=%d mode=%d targetAlt=%u javaAlt=%d (tidak paksa alt=1 bila hanya alt=0)",
                      fd, mode, targetAlt, javaAltSelected ? 1 : 0);
        LOGI("%s", buf);
        appendInitLog(buf);
    }

    if (targetAlt > 0 && !javaAltSelected) {
        usbdevfs_setinterface setIf{0, targetAlt};
        int setRc = ioctl(g_fd, USBDEVFS_SETINTERFACE, &setIf);
        int setErr = (setRc < 0) ? errno : 0;
        char buf[160];
        std::snprintf(buf, sizeof(buf), "USBDEVFS_SETINTERFACE(0,%u) rc=%d(e=%d)", targetAlt, setRc, setErr);
        if (setRc < 0) LOGE("%s", buf); else LOGI("%s", buf);
        appendInitLog(buf);
    }

    // Jeda 100ms setelah klaim/set interface sebelum mengirim perintah register PS1080 pertama
    usleep(100000);

    auto runRegInitSeq = [&]() -> int {
        int lastErr = 0;
        auto step = [&](uint16_t reg, uint16_t val) -> bool {
            int e = 0;
            if (ps1080WriteReg(g_fd, reg, val, true, &e) < 0) {
                lastErr = e;
                return false;
            }
            return true;
        };

        // Komposisi register Depth 11-bit libfreenect awal (menyalakan laser proyektor IR)
        if (!step(0x0105, 0x0000)) return lastErr ? lastErr : -1; // Mirror Depth off
        if (!step(0x0006, 0x0000)) return lastErr ? lastErr : -1; // Stop Depth dulu sebelum rekonfigurasi
        usleep(40000);
        if (!step(0x0012, 0x0003)) return lastErr ? lastErr : -1; // 11-bit packed depth
        if (!step(0x0013, 0x0001)) return lastErr ? lastErr : -1; // 640x480
        if (!step(0x0014, 0x001E)) return lastErr ? lastErr : -1; // 30 fps
        if (!step(0x0006, 0x0002)) return lastErr ? lastErr : -1; // Depth ON -> laser proyektor IR menyala
        if (!step(0x0017, 0x0000)) return lastErr ? lastErr : -1; // Finalisasi Depth
        return 0;
    };

    int seqRes = runRegInitSeq();
    if (seqRes != 0) {
        if (seqRes == ENODEV || seqRes == EBADF || seqRes == ESHUTDOWN) {
            appendInitLog("USB OTG terputus saat inisialisasi (ENODEV/EBADF).");
            g_fd = -1;
            return -seqRes;
        }
        // JANGAN panggil USBDEVFS_RESET di Android OTG karena memicu putus-nyambung & errno=110!
        appendInitLog("Ada register gagal -> flush EP0, tunggu 220ms & ulangi urutan tanpa reset USB...");
        flushEp0In(g_fd);
        usleep(220000);
        int retryRes = runRegInitSeq();
        if (retryRes != 0) {
            appendInitLog("DIAGNOSIS: PS1080 EP0 tetap gagal (ETIMEDOUT/EPROTO). Cabut adaptor 12V Kinect & kabel OTG 5 detik (disarankan Hub OTG berdaya eksternal).");
            g_fd = -1;
            return -(retryRes > 0 ? retryRes : 110);
        }
    }

    // Jeda 60ms agar firmware menyalakan laser/endpoint sebelum pembacaan URB dimulai
    usleep(60000);
    appendInitLog("Depth ON (laser aktif) + jeda 60ms selesai, mulai thread URB ISO");

    g_running.store(true);
    g_usbThread = std::thread(usbIsoThreadMain);
    LOGI("Kinect OTG Depth dimulai FD=%d EP_D=0x%02x(%dB)", fd, g_epDepth, g_pktDepth);
    return 0;
}

extern "C" JNIEXPORT jint JNICALL
Java_com_kinectviewer_otg_MainActivity_nativePollDepth(
        JNIEnv* env, jobject /*thiz*/, jobject depthBuf, jboolean allowDepth) {
    bool copyDepth = false;
    {
        std::lock_guard<std::mutex> lock(g_frameMutex);
        if (allowDepth && g_depthReady) {
            std::memcpy(g_depthScratch, g_depthReadyBuf, DEPTH_PACKED_SIZE);
            std::memcpy(g_depthScratchStart, g_depthReadyStart, sizeof(g_depthReadyStart));
            std::memcpy(g_depthScratchEnd, g_depthReadyEnd, sizeof(g_depthReadyEnd));
            g_depthScratchStride = g_depthReadyStride;
            g_depthReady = false;
            copyDepth = true;
        }
    }

    if (copyDepth) {
        auto* out = static_cast<uint8_t*>(env->GetDirectBufferAddress(depthBuf));
        if (out) {
            unpackDepth11Bit(g_depthScratch, g_depthUnpacked);
            if (!g_bandRawPrinted && g_totalDepthFrames >= 8) {
                g_bandRawPrinted = true;
                static constexpr int SAMPLE_ROWS[6] = {40, 120, 200, 280, 340, 420};
                char bbuf[260];
                int bp = std::snprintf(bbuf, sizeof(bbuf), "BAND_RAW");
                for (int rIdx = 0; rIdx < 6; ++rIdx) {
                    int row = SAMPLE_ROWS[rIdx];
                    int base = row * WIDTH;
                    int c0 = 0, c2047 = 0, cValid = 0;
                    for (int x = 0; x < WIDTH; ++x) {
                        uint16_t v = g_depthUnpacked[base + x] & 0x7FF;
                        if (v == 0) c0++;
                        else if (v == 2047) c2047++;
                        else cValid++;
                    }
                    if (bp > 0 && bp < static_cast<int>(sizeof(bbuf)) - 36) {
                        bp += std::snprintf(bbuf + bp, sizeof(bbuf) - bp, " y%d=%d/%d/%d", row, cValid, c2047, c0);
                    }
                }
                appendInitLog(bbuf);
            }
            fillDepthGapsFromNeighbors(g_depthUnpacked, g_depthScratchStart, g_depthScratchEnd, g_depthScratchStride);
            renderDepthRgba(g_depthUnpacked, out);
            return 1;
        }
    }
    return 0;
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
        ps1080WriteReg(g_fd, 0x0006, 0x0000, false);
        usleep(50000);
        g_fd = -1;
    }
    LOGI("Kinect OTG dihentikan.");
}
