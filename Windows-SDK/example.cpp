#include <windows.h>
#include <stdio.h>
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <signal.h>
#include <thread>
#include <chrono>
#include <mutex>
#include <condition_variable>
#include <vector>
#include <algorithm>

#include "Insight9SDK.h"
#include "example_log.hpp"
#include <opencv2/opencv.hpp>
#include "chroma_upsample.hpp"
#include <atomic>
#include <time.h>

static volatile BOOL keep_running = TRUE;
static volatile LONGLONG last_image_time = 0;
static volatile LONGLONG last_image_time_per_cam[3] = {0, 0, 0};
static CRITICAL_SECTION g_sdk_op_lock;

BOOL WINAPI console_handler(DWORD dwCtrlType) {
    if (dwCtrlType == CTRL_C_EVENT || dwCtrlType == CTRL_BREAK_EVENT) {
        keep_running = FALSE;
        return TRUE;
    }
    return FALSE;
}

struct cam_stats {
    uint64_t cb_count;
    uint64_t last_ts;
    size_t last_size;
    int width;
    int height;
    unsigned int format;
};

struct hid_stats {
    uint64_t cb_count;
    uint64_t last_ts;
};

struct imu_latest_sample {
    float ax, ay, az;
    float gx, gy, gz;
};

struct vio_latest_sample {
    float px, py, pz;
    float qx, qy, qz, qw;
};

static struct cam_stats g_stats[3];
static struct hid_stats g_imu_stats;
static struct hid_stats g_vio_stats;
static struct imu_latest_sample g_imu_latest;
static struct vio_latest_sample g_vio_latest;
static LARGE_INTEGER g_img_last_print;
static LARGE_INTEGER g_hid_last_print;
static CRITICAL_SECTION g_stats_lock;
static int g_img_stats_inited = 0;
static int g_hid_stats_inited = 0;
static int vio_status_raw = -1;

static int gray_fps_state = 0;
static const int GRAY_FPS_VALUES[] = {20,30,40,50,60};

// ==================== Display / depth-to-RGB alignment ====================
// Grid layout (single fixed window):
//   top-left = left eye, bottom-left = right eye,
//   top-right = raw depth, bottom-right = RGB with aligned depth overlaid.
enum { PANEL_LEFT = 0, PANEL_RIGHT = 1, PANEL_DEPTH = 2, PANEL_RGB = 3, PANEL_COUNT = 4 };
static const int CELL_W = 544;            // sensor panel width
static const int CELL_H = 640;            // sensor panel height (one stereo eye / valid depth rows)
static const int RGB_W  = 544;            // RGB shown at half of its 1088x1920 native size
static const int RGB_H  = 960;
static const double DISPLAY_SCALE = 0.6;  // shrink the composite so the window fits the screen

// Producer/consumer staging: the capture callback only copies raw bytes here so
// it returns immediately (never throttling the SDK's per-camera capture thread).
struct raw_frame {
    std::vector<uint8_t> data;
    int width = 0;
    int height = 0;
    unsigned int fmt = 0;
    bool has_new = false;
};
static std::mutex g_raw_lock;
static std::condition_variable g_raw_cv;
static raw_frame g_raw[3];

// Decoded panels + colorized aligned depth, written by worker threads and read
// by the display thread. g_panel_lock guards this handoff.
static std::mutex g_panel_lock;
// Chroma upsampling for NV12/YUYV. 'c' cycles modes, 's' saves the full-res RGB frame.
static std::atomic<int> g_chroma_mode{(int)ChromaMode::Guided};
static cv::Mat g_panel[PANEL_COUNT];
static cv::Mat g_aligned_color;   // aligned depth, colorized (RGB-sized, BGR)
static cv::Mat g_aligned_mask;    // valid-pixel mask for the overlay (RGB-sized, 8U)

// Calibration for depth->RGB alignment, read once at startup.
static bool g_calib_ready = false;
static camera_calib g_left_calib;
static camera_calib g_rgb_calib;

static double get_elapsed_seconds(LARGE_INTEGER start, LARGE_INTEGER end) {
    LARGE_INTEGER freq;
    QueryPerformanceFrequency(&freq);
    return (double)(end.QuadPart - start.QuadPart) / (double)freq.QuadPart;
}

static void reset_img_stats(void) {
    for (int i = 0; i < 3; i++) {
        g_stats[i].cb_count = 0;
    }
}

static void reset_hid_stats(void) {
    g_imu_stats.cb_count = 0;
    g_vio_stats.cb_count = 0;
}

static void ensure_img_stats_initialized_locked(void) {
    if (!g_img_stats_inited) {
        reset_img_stats();
        QueryPerformanceCounter(&g_img_last_print);
        g_img_stats_inited = 1;
    }
}

static void ensure_hid_stats_initialized_locked(void) {
    if (!g_hid_stats_inited) {
        reset_hid_stats();
        QueryPerformanceCounter(&g_hid_last_print);
        g_hid_stats_inited = 1;
    }
}

static const char* image_format_to_string(unsigned int format) {
    switch (format) {
        case 0x47504A4D: return "MJPEG";  // 'MJPG'
        case 0x59455247: return "GREY";   // 'GREY'
        case 0x36315A:   return "Z16";    // 'Z16 '
        case 0x32595559: return "YUYV";   // 'YUYV'
        case 0x49385956: return "Y8I";    // 'Y8I '
        case 0x42475200: return "RGB8";   // 'RGB8'
        case 0x3231564E: return "NV12";   // 'NV12'
        default: return "UNKNOWN";
    }
}

static const char* pixel_format_to_string(PixelFormat format) {
    switch (format) {
        case PixelFormat::MJPEG: return "MJPEG";
        case PixelFormat::GREY:  return "GREY";
        case PixelFormat::Z16:   return "Z16";
        case PixelFormat::RGB8:  return "RGB8";
        case PixelFormat::Y8I:   return "Y8I";
        case PixelFormat::YUYV:  return "YUYV";
        case PixelFormat::NV12:  return "NV12";
        default: return "UNKNOWN";
    }
}


static const char* vio_status_to_string(VioStatus status) {
    switch (status) {
        case VioStatus::NOT_INITED:         return "NOT_INITED";
        case VioStatus::RESTARTING:         return "RESTARTING";
        case VioStatus::STOPPED:            return "STOPPED";
        case VioStatus::TRACKING:           return "TRACKING";
        case VioStatus::TRACKING_STATIC:    return "TRACKING_STATIC";
        case VioStatus::TRACKINGLOST:       return "TRACKINGLOST";
        case VioStatus::DATA_LOST:          return "DATA_LOST";
        default:                            return "UNKNOWN";
    }
}

static void maybe_print_img_stats_locked(void) {
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    double elapsed = get_elapsed_seconds(g_img_last_print, now);
    if (elapsed < 1.0) return;

    printf("\n========= Image Callbacks : 1/s =========\n");
    for (int i = 0; i < 3; i++) {
        const struct cam_stats* cs = &g_stats[i];
        printf("IMG[%d]: fps=%.1f ts=%llu size=%zu %dx%d format=%s\n",
               i,
               cs->cb_count / elapsed,
               (unsigned long long)cs->last_ts,
               cs->last_size,
               cs->width,
               cs->height,
               image_format_to_string(cs->format));
    }
    fflush(stdout);

    reset_img_stats();
    g_img_last_print = now;
}

static void maybe_print_hid_stats_locked(void) {
    LARGE_INTEGER now;
    QueryPerformanceCounter(&now);
    double elapsed = get_elapsed_seconds(g_hid_last_print, now);
    if (elapsed < 0.5) return;

    printf("\n========= HID Callbacks : 0.5/s =========\n");
    printf("IMU: hz=%.1f ax=%f ay=%f az=%f gx=%f gy=%f gz=%f ts=%llu\n",
           g_imu_stats.cb_count / elapsed,
           g_imu_latest.ax, g_imu_latest.ay, g_imu_latest.az,
           g_imu_latest.gx, g_imu_latest.gy, g_imu_latest.gz,
           (unsigned long long)g_imu_stats.last_ts);
    printf("VIO: hz=%.1f pos=(%f %f %f) ori=(%f %f %f %f) ts=%llu\n",
           g_vio_stats.cb_count / elapsed,
           g_vio_latest.px, g_vio_latest.py, g_vio_latest.pz,
           g_vio_latest.qx, g_vio_latest.qy, g_vio_latest.qz, g_vio_latest.qw,
           (unsigned long long)g_vio_stats.last_ts);
    fflush(stdout);

    if (insight9_receive_get_vio_status(&vio_status_raw) == 0) {
        VioStatus vio_status = static_cast<VioStatus>(vio_status_raw);
        printf("\nCurrent VIO status: %s (%d)\n\n", vio_status_to_string(vio_status), vio_status_raw);
    } else {
        printf("Failed to get VIO status\n");
    }

    reset_hid_stats();
    g_hid_last_print = now;
}

static void update_hid_stats(struct hid_stats* s, uint64_t ts) {
    s->cb_count++;
    s->last_ts = ts;
}

void print_device_capabilities() {
    printf("\n========================================\n");
    printf("    Device Capabilities Information\n");
    printf("========================================\n");

    const DeviceCapabilities_t* caps = insight9_receive_get_device_capabilities_ptr();
    if (!caps) {
        printf("Failed to get device capabilities (SDK not initialized?)\n");
        return;
    }

    printf("\n[RGB Camera - cam_id: 0]\n");
    printf("  Total capabilities: %zu\n", caps->rgb_capabilities.size());
    if (caps->rgb_default.valid) {
        printf("  Default: %dx%d@%d, format=%s\n", 
               caps->rgb_default.width, 
               caps->rgb_default.height,
               caps->rgb_default.fps, 
               pixel_format_to_string(caps->rgb_default.format));
    }
    printf("  All supported formats:\n");
    for (size_t i = 0; i < caps->rgb_capabilities.size(); ++i) {
        const auto& cap = caps->rgb_capabilities[i];
        printf("    [%zu] %dx%d@%d, format=%s%s\n", 
               i, cap.width, cap.height, cap.fps, 
               pixel_format_to_string(cap.format),
               (i == 0) ? " (default)" : "");
    }

    printf("\n[Gray Camera - cam_id: 1]\n");
    printf("  Total capabilities: %zu\n", caps->gray_capabilities.size());
    if (caps->gray_default.valid) {
        printf("  Default: %dx%d@%d, format=%s\n", 
               caps->gray_default.width, 
               caps->gray_default.height,
               caps->gray_default.fps, 
               pixel_format_to_string(caps->gray_default.format));
    }
    printf("  All supported formats:\n");
    for (size_t i = 0; i < caps->gray_capabilities.size(); ++i) {
        const auto& cap = caps->gray_capabilities[i];
        printf("    [%zu] %dx%d@%d, format=%s%s\n", 
               i, cap.width, cap.height, cap.fps, 
               pixel_format_to_string(cap.format),
               (i == 0) ? " (default)" : "");
    }

    printf("\n[Depth Camera - cam_id: 2]\n");
    printf("  Total capabilities: %zu\n", caps->depth_capabilities.size());
    if (caps->depth_default.valid) {
        printf("  Default: %dx%d@%d, format=%s\n", 
               caps->depth_default.width, 
               caps->depth_default.height,
               caps->depth_default.fps, 
               pixel_format_to_string(caps->depth_default.format));
    }
    printf("  All supported formats:\n");
    for (size_t i = 0; i < caps->depth_capabilities.size(); ++i) {
        const auto& cap = caps->depth_capabilities[i];
        printf("    [%zu] %dx%d@%d, format=%s%s\n", 
               i, cap.width, cap.height, cap.fps, 
               pixel_format_to_string(cap.format),
               (i == 0) ? " (default)" : "");
    }

    printf("\n========================================\n");
}

void print_device_capabilities_by_index() {
    printf("\n========================================\n");
    printf("    Device Capabilities (by index)\n");
    printf("========================================\n");

    const char* names[] = {"RGB", "Gray", "Depth"};
    for (int cam_id = 0; cam_id < 3; ++cam_id) {
        printf("\n[%s Camera - cam_id: %d]\n", names[cam_id], cam_id);
        
        int count = 0;
        if (insight9_receive_get_device_capability_count(cam_id, &count) != 0) {
            printf("  Failed to get capability count\n");
            continue;
        }
        printf("  Total capabilities: %d\n", count);
        
        DeviceCapability defaultCap;
        if (insight9_receive_get_device_default_capability(cam_id, &defaultCap) == 0) {
            printf("  Default: %dx%d@%d, format=%s\n", 
                   defaultCap.width, defaultCap.height,
                   defaultCap.fps, pixel_format_to_string(defaultCap.format));
        }
        
        printf("  All supported formats:\n");
        for (int i = 0; i < count; ++i) {
            DeviceCapability cap;
            if (insight9_receive_get_device_capability_by_index(cam_id, i, &cap) == 0) {
                printf("    [%d] %dx%d@%d, format=%s%s\n", 
                       i, cap.width, cap.height, cap.fps,
                       pixel_format_to_string(cap.format),
                       (i == 0) ? " (default)" : "");
            }
        }
    }
    printf("\n========================================\n");
}

bool select_best_resolution(int cam_id, int target_width, int target_height, 
                            int target_fps, DeviceCapability* selected) {
    if (!selected) return false;
    
    int count = 0;
    if (insight9_receive_get_device_capability_count(cam_id, &count) != 0 || count == 0) {
        return false;
    }
    
    int best_score = -1;
    DeviceCapability best_cap;
    best_cap.valid = false;
    
    for (int i = 0; i < count; ++i) {
        DeviceCapability cap;
        if (insight9_receive_get_device_capability_by_index(cam_id, i, &cap) != 0) {
            continue;
        }
        
        int score = abs(cap.width - target_width) + 
                   abs(cap.height - target_height) + 
                   abs(cap.fps - target_fps) * 2;
        
        if (best_score == -1 || score < best_score) {
            best_score = score;
            best_cap = cap;
        }
    }
    
    if (best_cap.valid) {
        *selected = best_cap;
        return true;
    }
    
    return false;
}

void my_image_cb(int cam_id, uint8_t* data, size_t size,
                 int width, int height, unsigned int format,
                 uint64_t timestamp, void* userdata) {
    if (cam_id < 0 || cam_id >= 3) return;
    InterlockedExchange64(&last_image_time, GetTickCount64());
    InterlockedExchange64(&last_image_time_per_cam[cam_id], GetTickCount64());

    EnterCriticalSection(&g_stats_lock);
    ensure_img_stats_initialized_locked();
    struct cam_stats* s = &g_stats[cam_id];
    s->cb_count++;
    s->last_ts = timestamp;
    s->last_size = size;
    s->width = width;
    s->height = height;
    s->format = format;
    maybe_print_img_stats_locked();
    LeaveCriticalSection(&g_stats_lock);

    // Cheap hand-off to the per-camera worker: just copy the raw bytes.
    {
        std::lock_guard<std::mutex> lk(g_raw_lock);
        raw_frame &rf = g_raw[cam_id];
        rf.data.assign(data, data + size);
        rf.width = width;
        rf.height = height;
        rf.fmt = format;
        rf.has_new = true;
    }
    g_raw_cv.notify_all();
}

void my_imu_cb(float ax, float ay, float az,
               float gx, float gy, float gz,
               uint64_t timestamp, void* userdata) {
    EnterCriticalSection(&g_stats_lock);
    ensure_hid_stats_initialized_locked();
    update_hid_stats(&g_imu_stats, timestamp);
    g_imu_latest.ax = ax; g_imu_latest.ay = ay; g_imu_latest.az = az;
    g_imu_latest.gx = gx; g_imu_latest.gy = gy; g_imu_latest.gz = gz;
    maybe_print_hid_stats_locked();
    LeaveCriticalSection(&g_stats_lock);
}

void my_vio_cb(float px, float py, float pz,
               float qx, float qy, float qz, float qw,
               uint64_t timestamp, void* userdata) {
    EnterCriticalSection(&g_stats_lock);
    ensure_hid_stats_initialized_locked();
    update_hid_stats(&g_vio_stats, timestamp);
    g_vio_latest.px = px; g_vio_latest.py = py; g_vio_latest.pz = pz;
    g_vio_latest.qx = qx; g_vio_latest.qy = qy; g_vio_latest.qz = qz; g_vio_latest.qw = qw;
    maybe_print_hid_stats_locked();
    LeaveCriticalSection(&g_stats_lock);
}


// Route a decoded BGR frame to its panel by camera id rather than by pixel
// format: the stereo camera can also stream colour (YUYV/NV12/MJPEG on some
// units), so a colour format does not mean "the RGB camera". Stereo frames are
// always the two eyes stacked top-to-bottom and are split here into the
// left/right panels. eye_h is the height of one eye; 0 means rows / 2.
static void publish_frame(int cam_id, const cv::Mat &img, int eye_h = 0) {
    if (img.empty()) return;
    std::lock_guard<std::mutex> lk(g_panel_lock);
    switch (cam_id) {
        case INSIGHT9_CAM_GRAY: {
            if (eye_h <= 0) eye_h = img.rows / 2;
            if (eye_h <= 0 || 2 * eye_h > img.rows) return;
            g_panel[PANEL_LEFT]  = img.rowRange(0, eye_h);
            g_panel[PANEL_RIGHT] = img.rowRange(eye_h, 2 * eye_h);
            break;
        }
        case INSIGHT9_CAM_RGB:
            g_panel[PANEL_RGB] = img;
            break;
        case INSIGHT9_CAM_DEPTH:
            g_panel[PANEL_DEPTH] = img;
            break;
        default:
            break;
    }
}

// Decode one raw frame into BGR panel(s); for depth, also align it to RGB and
// build the colorized overlay. Runs on a per-camera worker thread.
static void process_raw_frame(int cam_id, const raw_frame& rf) {
    const uint8_t* data = rf.data.data();
    size_t size = rf.data.size();
    int w = rf.width, h = rf.height;

    if (rf.fmt == 0x47504A4D) {  // MJPEG
        // Reject truncated frames: require SOI (FFD8)...EOI (FFD9).
        bool valid_jpeg = size >= 4 &&
                          data[0] == 0xFF && data[1] == 0xD8 &&
                          data[size - 2] == 0xFF && data[size - 1] == 0xD9;
        if (!valid_jpeg) return;

        // Strip the firmware's non-standard 16-byte APP1 "TS__" segment after
        // the SOI (its bogus length otherwise desyncs libjpeg -> garbled color).
        std::vector<uint8_t> buf;
        if (size > 18 && data[2] == 0xFF && data[3] == 0xE1 &&
            memcmp(data + 6, "TS__", 4) == 0) {
            buf.reserve(size - 16);
            buf.insert(buf.end(), data, data + 2);
            buf.insert(buf.end(), data + 18, data + size);
        } else {
            buf.assign(data, data + size);
        }

        cv::Mat rgb = cv::imdecode(buf, cv::IMREAD_COLOR);
        publish_frame(cam_id, rgb);
    } else if (rf.fmt == 0x59455247) {  // GREY
        // Grayscale. On the stereo camera the two eyes are stacked vertically
        // and the final row carries timestamps, hence eye_h = (h - 1) / 2.
        if (w > 0 && h > 0 && size >= (size_t)w * h) {
            int eye_h = (h - 1) / 2;
            cv::Mat full(h, w, CV_8UC1, (void*)data);
            cv::Mat bgr;
            cv::cvtColor(full, bgr, cv::COLOR_GRAY2BGR);
            publish_frame(cam_id, bgr, eye_h);
        }
    } else if (rf.fmt == 0x36315A) {  // Z16
        // Depth: 16-bit; last 2 rows are metadata.
        if (w <= 0 || h <= 0 || size < (size_t)w * h * 2) return;
        int valid_h = h - 2;

        // Raw depth colormap for the top-right panel.
        cv::Mat depth(valid_h, w, CV_16UC1, (void*)data);
        cv::Mat depth8, depth_bgr;
        cv::normalize(depth, depth8, 0, 255, cv::NORM_MINMAX, CV_8UC1);
        cv::applyColorMap(depth8, depth_bgr, cv::COLORMAP_JET);

        // Align the depth onto the RGB image plane and colorize it for overlay.
        cv::Mat acolor, amask;
        if (g_calib_ready) {
            int rgb_w = (int)g_rgb_calib.intrinsics.width;
            int rgb_h = (int)g_rgb_calib.intrinsics.height;
            if (rgb_w > 0 && rgb_h > 0) {
                std::vector<uint16_t> aligned((size_t)rgb_w * rgb_h);
                if (insight9_receive_align_depth_to_rgb(
                        (const uint16_t*)data, w, valid_h,
                        &g_left_calib, &g_rgb_calib,
                        aligned.data(), rgb_w, rgb_h) == 0) {
                    cv::Mat a16(rgb_h, rgb_w, CV_16UC1, aligned.data());
                    amask = a16 > 0;
                    double dmin = 0, dmax = 0;
                    cv::minMaxLoc(a16, &dmin, &dmax, nullptr, nullptr, amask);
                    cv::Mat a8;
                    double scale = (dmax > dmin) ? 255.0 / (dmax - dmin) : 1.0;
                    a16.convertTo(a8, CV_8UC1, scale, -dmin * scale);
                    cv::applyColorMap(a8, acolor, cv::COLORMAP_JET);
                    acolor.setTo(cv::Scalar(0, 0, 0), ~amask);
                }
            }
        }

        publish_frame(cam_id, depth_bgr);
        std::lock_guard<std::mutex> lk(g_panel_lock);
        g_aligned_color = acolor;   // empty if calib/align unavailable
        g_aligned_mask = amask;
    } else if (rf.fmt == 0x32595559) { // YUYV
        if (w <= 0 || h <= 0 || size < (size_t)w * h * 2) return;
        
        cv::Mat bgr = yuyv_to_bgr(data, w, h, (ChromaMode)g_chroma_mode.load());
        
        publish_frame(cam_id, bgr);
    } else if (rf.fmt == 0x3231564E) { // NV12
        if (w <= 0 || h <= 0 || size < (size_t)w * h * 3 / 2) return;
        
        cv::Mat bgr = nv12_to_bgr(data, w, h, (ChromaMode)g_chroma_mode.load());
        
        publish_frame(cam_id, bgr);
    } else if (rf.fmt == 0x49385956) { // Y8I
        if (w <= 0 || h <= 0 || size < (size_t)w * h * 2) return;

        cv::Mat interleaved(h, w, CV_8UC2, (void*)data);
        std::vector<cv::Mat> channels(2);
        cv::split(interleaved, channels);

        // Y8I interleaves the two eyes per pixel; stack them top-to-bottom
        // like the other stereo formats and let publish_frame() split them.
        cv::Mat stacked, bgr;
        cv::vconcat(channels[0], channels[1], stacked);
        cv::cvtColor(stacked, bgr, cv::COLOR_GRAY2BGR);
        publish_frame(cam_id, bgr, h);
    }
}

// One dedicated worker thread per camera: waits for its latest raw frame and
// decodes independently, so a slow stream never delays the others.
static void camera_worker(int cam_id) {
    while (keep_running) {
        raw_frame local;
        {
            std::unique_lock<std::mutex> lk(g_raw_lock);
            g_raw_cv.wait(lk, [cam_id] {
                return !keep_running || g_raw[cam_id].has_new;
            });
            if (!keep_running) break;
            std::swap(local, g_raw[cam_id]);
            g_raw[cam_id].has_new = false;
        }
        process_raw_frame(cam_id, local);
    }
}

void toggle_gray_camera_fps() {
    LONGLONG now = GetTickCount64();
    LONGLONG grayLast = last_image_time_per_cam[1];
    constexpr LONGLONG kGrayStreamTimeoutMs = 3000;   // 阈值可以按实际需要调，跟 reconnect 那边的 5000ms 不用完全一致

    if (grayLast == 0 || (now - grayLast) > kGrayStreamTimeoutMs) {
        printf("[FPS] Gray camera has no active video stream, skip FPS switch\n");
        return;   // 直接跳过，不进入下面真正切换 fps 的逻辑
    }
    
    int new_fps = GRAY_FPS_VALUES[gray_fps_state];
    printf("new_fps = %d | gray_fps_state = %d\n", new_fps, gray_fps_state);
    gray_fps_state = (gray_fps_state + 1) % 5;

    printf("\n========= Switching Gray Camera FPS =========\n");
    printf("New FPS: %d\n", new_fps);

    EnterCriticalSection(&g_sdk_op_lock);
    if (insight9_receive_switch_camera_fps(1, new_fps) == 0) {
        printf("Gray camera switched to %d FPS\n", new_fps);
    } else {
        printf("Failed to switch gray camera FPS!\n");
    }
    LeaveCriticalSection(&g_sdk_op_lock);
}

static void print_usage(const char *prog) {
    printf("Usage: %s [-l]\n", prog);
    printf("  -l    also save the run log to example_YYYYMMDD_HHMMSS.log in the current directory\n");
    printf("Keys in the viewer window:\n");
    printf("  c     cycle chroma upsampling for NV12/YUYV: nearest -> bilinear -> guided (default)\n");
    printf("  s     save the current full-resolution RGB frame as PNG\n");
    printf("  q/Esc quit\n");
}

int main(int argc, char **argv) {
    ExampleLog run_log;   // first, so it is the last thing torn down
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-l") == 0) {
            run_log.start("example");
        } else {
            print_usage(argv[0]);
            return (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) ? 0 : 1;
        }
    }

    SetConsoleCtrlHandler(console_handler, TRUE);
    InitializeCriticalSection(&g_stats_lock);
    InitializeCriticalSection(&g_sdk_op_lock);

    int active_cam = -1;
    camera_params params = {0};

    if (insight9_receive_init_default() != 0) {
        fprintf(stderr, "SDK init failed\n");
        DeleteCriticalSection(&g_stats_lock);
        return -1;
    }
    
    print_device_capabilities();
    
    print_device_capabilities_by_index();
    
    printf("\n========================================\n");
    printf("    Resolution Selection Demo\n");
    printf("========================================\n");
    
    DeviceCapability selected;
    if (select_best_resolution(0, 1920, 1080, 30, &selected)) {
        printf("Best match for 1920x1080@30 on RGB: %dx%d@%d, format=%s\n",
               selected.width, selected.height, selected.fps,
               pixel_format_to_string(selected.format));
    }
    
    if (select_best_resolution(1, 640, 480, 30, &selected)) {
        printf("Best match for 640x480@30 on Gray: %dx%d@%d, format=%s\n",
               selected.width, selected.height, selected.fps,
               pixel_format_to_string(selected.format));
    }
    
    if (select_best_resolution(2, 640, 480, 30, &selected)) {
        printf("Best match for 640x480@30 on Depth: %dx%d@%d, format=%s\n",
               selected.width, selected.height, selected.fps,
               pixel_format_to_string(selected.format));
    }
    printf("========================================\n\n");

    insight9_receive_register_image_callback(my_image_cb, NULL);
    insight9_receive_register_imu_callback(my_imu_cb, NULL);
    insight9_receive_register_vio_callback(my_vio_cb, NULL);

    if (insight9_receive_start() != 0) {
        fprintf(stderr, "SDK start failed\n");
        insight9_receive_cleanup();
        DeleteCriticalSection(&g_stats_lock);
        return -1;
    }

    printf("\n================ Extension Unit Control Test ================\n");
    printf("\n---------------- camera params control ----------------\n");

    if (insight9_receive_get_active_camera(&active_cam) == 0) {
        printf("\nCurrent active camera: %d\n", active_cam);
        if (insight9_receive_get_camera_params(&params) == 0) {
            printf("Camera parameters retrieved successfully\n");
            insight9_receive_print_camera_params(&params);
        } else {
            printf("Failed to get camera parameters\n");
        }
    } else {
        printf("Failed to get active camera\n");
    }

    if (insight9_receive_get_camera_params_for(1, &params) == 0) {
        printf("Camera parameters for cam %d retrieved successfully\n", active_cam);
        insight9_receive_print_camera_params(&params);
    } else {
        printf("Failed to get camera parameters for cam %d\n", active_cam);
    }

    if (insight9_receive_get_active_camera(&active_cam) == 0) {
        printf("Current active camera: %d\n", active_cam);
    } else {
        printf("Failed to get active camera\n");
    }

    params.cam_id = 0;
    params.brightness = 80.0f;
    params.contrast = 1.2f;
    params.exposure_time = 0.015f;
    params.exposure_gain = 4.0f;
    params.auto_white_balance = 1;
    params.resolution = 0;
    params.frame_rate = 2;
    params.auto_exposure = 0;
    params.gamma_dark = 2.0f;
    params.hue = 40.0f;
    params.saturation = 1.0f;
    params.sharpness = 128;
    params.white_balance = 2.0f;
    params.decimation = 1;

    if (insight9_receive_set_camera_params_for(0, &params) == 0) {
        printf("Camera parameters set successfully\n");
        if (insight9_receive_get_camera_params_for(0, &params) == 0) {
            printf("Camera parameters for cam %d after setting:\n", 0);
            insight9_receive_print_camera_params(&params);
        } else {
            printf("Failed to get camera parameters for cam %d after setting\n", 0);
        }
    } else {
        printf("Failed to set camera parameters (invalid range or XU not available)\n");
    }

    printf("\n---------------- get looper info ----------------\n");

    int fps = 0;
    if (insight9_receive_get_current_fps(&fps) == 0) {
        printf("\nCurrent FPS for gray camera: %d\n", fps);
    } else {
        printf("Failed to get current FPS for gray camera\n");
    }

    uint64_t* timestamp_ptr = (uint64_t*)malloc(sizeof(uint64_t));
    insight9_receive_read_metadata_timestamp(0, timestamp_ptr);
    printf("metadata timestamp: %llu\n", *timestamp_ptr);
    free(timestamp_ptr);
    uint64_t* timestamp_ptr2 = (uint64_t*)malloc(sizeof(uint64_t));
    insight9_receive_read_metadata_timestamp(1, timestamp_ptr2);
    printf("metadata timestamp: %llu\n", *timestamp_ptr2);
    free(timestamp_ptr2);

    // Example: Read intrinsics/extrinsics of the three cameras
    {
        static const int calib_cams[] = {
            INSIGHT9_CALIB_CAM_LEFT, INSIGHT9_CALIB_CAM_RIGHT, INSIGHT9_CALIB_CAM_RGB
        };
        static const char *calib_names[] = {"left", "right", "rgb"};
        camera_calib calib;
        for (int i = 0; i < 3; i++) {
            if (insight9_receive_get_camera_calib(calib_cams[i], &calib) == 0) {
                printf("Calibration for %s camera:\n", calib_names[i]);
                insight9_receive_print_camera_calib(&calib);
            } else {
                printf("Failed to get calibration for %s camera\n", calib_names[i]);
            }
        }

        // Cache the LEFT + RGB calibration used to align depth onto RGB.
        if (insight9_receive_get_camera_calib(INSIGHT9_CALIB_CAM_LEFT, &g_left_calib) == 0 &&
            insight9_receive_get_camera_calib(INSIGHT9_CALIB_CAM_RGB, &g_rgb_calib) == 0) {
            g_calib_ready = true;
            printf("Depth->RGB alignment enabled (RGB %ux%u).\n",
                   g_rgb_calib.intrinsics.width, g_rgb_calib.intrinsics.height);
        } else {
            printf("Calibration unavailable; depth->RGB overlay disabled.\n");
        }
    }

    // Example: Read intrinsics/extrinsics of the three cameras
    {
        static const int calib_cams[] = {
            INSIGHT9_CALIB_CAM_LEFT, INSIGHT9_CALIB_CAM_RIGHT, INSIGHT9_CALIB_CAM_RGB
        };
        static const char *calib_names[] = {"left", "right", "rgb"};
        camera_calib calib;
        for (int i = 0; i < 3; i++) {
            if (insight9_receive_get_camera_calib(calib_cams[i], &calib) == 0) {
                printf("Calibration for %s camera:\n", calib_names[i]);
                insight9_receive_print_camera_calib(&calib);
            } else {
                printf("Failed to get calibration for %s camera\n", calib_names[i]);
            }
        }
    }

    printf("Current connected hardware type: %s\n", insight9_receive_get_hardware_type());
    InterlockedExchange64(&last_image_time, GetTickCount64());

    std::thread fps_switch_thread([]() {
        while (keep_running) {
            Sleep(10000);
            
            if (keep_running) {
                // toggle_gray_camera_fps();
                // insight9_receive_switch_camera_format(0, 720, 1200, PixelFormat::NV12);
            }
        }
    });

    printf("SDK started with 2 UVC devices\n");
    printf("  Camera 0: RGB\n");
    printf("  Camera 1: Composite stream (Gray frames)\n");
    printf("  Camera 2: Composite stream (Depth frames)\n");
    printf("Gray/Depth composite stream will toggle between 20fps and 30fps every 10 seconds\n");
    printf("SDK running, press Ctrl+C to stop...\n");
    // Fixed composite canvas layout.
    const cv::Rect roi_left(0, 0, CELL_W, CELL_H);          // top-left
    const cv::Rect roi_right(0, CELL_H, CELL_W, CELL_H);    // bottom-left
    const cv::Rect roi_depth(CELL_W, 0, CELL_W, CELL_H);    // top-right
    const cv::Rect roi_rgb(CELL_W, CELL_H, RGB_W, RGB_H);   // bottom-right
    const int canvas_w = CELL_W + std::max(CELL_W, RGB_W);
    const int canvas_h = std::max(CELL_H + CELL_H, CELL_H + RGB_H);

    const char* win_name = "Insight9 - L/R / Depth / RGB+AlignedDepth";
    cv::namedWindow(win_name, cv::WINDOW_AUTOSIZE);

    // auto blit = [](cv::Mat& canvas, const cv::Mat& panel, const cv::Rect& roi) {
    //     if (panel.empty()) return;
    //     cv::Mat dst = canvas(roi);
    //     cv::resize(panel, dst, dst.size());
    // };
    auto blit = [](cv::Mat& canvas, const cv::Mat& panel, const cv::Rect& roi) {
    if (panel.empty()) return;
    cv::Mat dst = canvas(roi);

    // 保持长宽比缩放，多余部分留黑边，而不是直接拉伸变形
    double scale = std::min((double)dst.cols / panel.cols, (double)dst.rows / panel.rows);
    int newW = (int)(panel.cols * scale);
    int newH = (int)(panel.rows * scale);
    cv::Mat resized;
    cv::resize(panel, resized, cv::Size(newW, newH));

    dst.setTo(cv::Scalar(0, 0, 0));  // 先清空这块区域
    cv::Mat sub = dst(cv::Rect((dst.cols - newW) / 2, (dst.rows - newH) / 2, newW, newH));
    resized.copyTo(sub);
};

    // One worker thread per stream (independent decoding + alignment).
    std::thread workers[3];
    for (int cam = 0; cam < 3; cam++) {
        workers[cam] = std::thread(camera_worker, cam);
    }

    while (keep_running) {
        // Grab the latest panels/overlay under the lock (cheap shallow copies),
        // then do the heavy compositing unlocked so workers are never blocked.
        cv::Mat left, right, depth, rgb, acolor, amask;
        {
            std::lock_guard<std::mutex> lk(g_panel_lock);
            left = g_panel[PANEL_LEFT];
            right = g_panel[PANEL_RIGHT];
            depth = g_panel[PANEL_DEPTH];
            rgb = g_panel[PANEL_RGB];
            acolor = g_aligned_color;
            amask = g_aligned_mask;
        }

        // Bottom-right = RGB with the aligned depth semi-transparently overlaid.
        cv::Mat rgb_view;
        if (!rgb.empty()) {
            rgb_view = rgb.clone();
            if (!acolor.empty() && acolor.size() == rgb.size() &&
                !amask.empty() && amask.size() == rgb.size()) {
                cv::Mat blend;
                cv::addWeighted(rgb, 0.5, acolor, 0.5, 0, blend);
                blend.copyTo(rgb_view, amask);
            }
        }

        cv::Mat canvas = cv::Mat::zeros(canvas_h, canvas_w, CV_8UC3);
        blit(canvas, left, roi_left);
        blit(canvas, right, roi_right);
        blit(canvas, depth, roi_depth);
        blit(canvas, rgb_view, roi_rgb);

        cv::Mat shown;
        cv::resize(canvas, shown, cv::Size(), DISPLAY_SCALE, DISPLAY_SCALE);
        cv::imshow(win_name, shown);

        int key = cv::waitKey(30);
        if (key == 'q' || key == 27) {
            keep_running = FALSE;
        } else if (key == 'c') {
            int m = (g_chroma_mode.load() + 1) % 3;
            g_chroma_mode.store(m);
            printf("Chroma upsampling: %s\n", chroma_mode_name((ChromaMode)m));
            fflush(stdout);
        } else if (key == 's' && !rgb.empty()) {
            char path[128];
            time_t t = time(NULL);
            struct tm tmv;
            localtime_s(&tmv, &t);
            static const char *tag[] = {"nearest", "bilinear", "guided"};
            snprintf(path, sizeof(path), "rgb_%04d%02d%02d_%02d%02d%02d_%s.png",
                     tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                     tmv.tm_hour, tmv.tm_min, tmv.tm_sec, tag[g_chroma_mode.load()]);
            if (cv::imwrite(path, rgb)) printf("Saved full-res RGB frame: %s\n", path);
            else printf("Failed to save %s\n", path);
            fflush(stdout);
        }
    }

    // Wake and join the worker threads.
    g_raw_cv.notify_all();
    for (int cam = 0; cam < 3; cam++) {
        if (workers[cam].joinable()) workers[cam].join();
    }
    cv::destroyAllWindows();
    if (fps_switch_thread.joinable()) fps_switch_thread.join();

    insight9_receive_stop();
    insight9_receive_cleanup();
    DeleteCriticalSection(&g_stats_lock);
    printf("Program exited.\n");
    return 0;
}