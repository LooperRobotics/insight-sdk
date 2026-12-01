// Chroma upsampling for subsampled YUV (NV12 4:2:0, YUYV 4:2:2) -> BGR.
//
// cv::cvtColor(COLOR_YUV2BGR_NV12 / _YUYV) replicates each chroma sample over
// its 2x2 (or 2x1) block, which shows up as staircase edges around saturated
// colors. This header offers two alternatives:
//
//   ChromaMode::Bilinear - chroma bilinearly upsampled; removes the staircase
//                          but slightly blurs color edges.
//   ChromaMode::Guided   - luma-guided upsampling (fast guided filter, He et al.
//                          2015): a local linear model chroma = a*Y + b is fit
//                          at chroma resolution, then a/b are upsampled and
//                          applied to the full-res Y, so color edges snap to the
//                          sharp luma edges.
//
// Color conversion is BT.601 limited range, matching OpenCV's NV12/YUYV paths.
#pragma once

#include <opencv2/opencv.hpp>
#include <stdint.h>
#include <algorithm>

enum class ChromaMode { Nearest = 0, Bilinear = 1, Guided = 2 };

static inline const char *chroma_mode_name(ChromaMode m) {
    switch (m) {
        case ChromaMode::Nearest:  return "nearest (cvtColor)";
        case ChromaMode::Bilinear: return "bilinear";
        case ChromaMode::Guided:   return "guided";
    }
    return "?";
}

struct GuidedChromaParams {
    int   radius = 1;     // box radius at chroma resolution (window = 2r+1 = 3x3,
                          // i.e. 6x6 luma pixels for NV12)
    float eps    = 16.f;  // regularization in 8-bit units^2 (~4 gray levels std).
                          // Raise it if luma noise starts leaking into chroma
                          // (color speckle in dark/noisy scenes); larger -> closer
                          // to bilinear, smaller -> follows Y edges harder.
};

namespace chroma_detail {

// Y: full-res CV_8UC1; UV: full-res CV_32FC2 (U, V in 0..255).
static inline cv::Mat yuv_float_to_bgr(const cv::Mat &Y, const cv::Mat &UV) {
    cv::Mat bgr(Y.size(), CV_8UC3);
    cv::parallel_for_(cv::Range(0, Y.rows), [&](const cv::Range &r) {
        for (int y = r.start; y < r.end; ++y) {
            const uint8_t *py = Y.ptr<uint8_t>(y);
            const float *puv  = UV.ptr<float>(y);
            uint8_t *out      = bgr.ptr<uint8_t>(y);
            for (int x = 0; x < Y.cols; ++x) {
                float c = 1.164383f * (py[x] - 16.f);
                float d = puv[2 * x]     - 128.f;  // Cb
                float e = puv[2 * x + 1] - 128.f;  // Cr
                out[3 * x + 0] = cv::saturate_cast<uint8_t>(c + 2.017232f * d);
                out[3 * x + 1] = cv::saturate_cast<uint8_t>(c - 0.391762f * d - 0.812968f * e);
                out[3 * x + 2] = cv::saturate_cast<uint8_t>(c + 1.596027f * e);
            }
        }
    });
    return bgr;
}

// Y: full-res CV_8UC1, UVlo: chroma-res CV_8UC2. Returns full-res CV_32FC2.
static inline cv::Mat upsample_bilinear(const cv::Mat &Y, const cv::Mat &UVlo) {
    cv::Mat uvf, up;
    UVlo.convertTo(uvf, CV_32F);
    cv::resize(uvf, up, Y.size(), 0, 0, cv::INTER_LINEAR);
    return up;
}

// Returns BGR directly: the full-res step chroma = A*Y + B is fused into the
// color conversion loop so no full-res float chroma planes are materialized.
static inline cv::Mat convert_guided(const cv::Mat &Y, const cv::Mat &UVlo,
                                     const GuidedChromaParams &prm) {
    const cv::Size lo = UVlo.size();
    const cv::Size win(2 * prm.radius + 1, 2 * prm.radius + 1);
    // cv::boxFilter is single-threaded; run it on row stripes in parallel. ROIs are
    // not BORDER_ISOLATED, so stripes read real neighbor rows -> identical result.
    auto box = [&](const cv::Mat &src) {
        cv::Mat dst(src.size(), src.type());
        const int stripes = (std::max)(1, (std::min)(cv::getNumThreads(), src.rows / 32));  // () guards <windows.h> min/max macros
        cv::parallel_for_(cv::Range(0, stripes), [&](const cv::Range &r) {
            for (int i = r.start; i < r.end; ++i) {
                const int y0 = src.rows * i / stripes, y1 = src.rows * (i + 1) / stripes;
                cv::Mat d = dst.rowRange(y0, y1);
                cv::boxFilter(src.rowRange(y0, y1), d, CV_32F, win, cv::Point(-1, -1),
                              true, cv::BORDER_REFLECT);
            }
        });
        return dst;
    };

    // Guide at chroma resolution (area average = what the ISP fed into subsampling).
    cv::Mat Ilo;
    cv::resize(Y, Ilo, lo, 0, 0, cv::INTER_AREA);

    // One pass: F1 = (I, U, V), F2 = (I*I, I*U, I*V), then box-average both.
    // (Mat expressions are single-threaded; explicit parallel loops are ~5x faster.)
    cv::Mat F1(lo, CV_32FC3), F2(lo, CV_32FC3);
    cv::parallel_for_(cv::Range(0, lo.height), [&](const cv::Range &r) {
        for (int y = r.start; y < r.end; ++y) {
            const uint8_t *pi = Ilo.ptr<uint8_t>(y);
            const uint8_t *pp = UVlo.ptr<uint8_t>(y);
            float *f1 = F1.ptr<float>(y), *f2 = F2.ptr<float>(y);
            for (int x = 0; x < lo.width; ++x) {
                float i = pi[x], u = pp[2 * x], v = pp[2 * x + 1];
                f1[3 * x] = i;     f1[3 * x + 1] = u;     f1[3 * x + 2] = v;
                f2[3 * x] = i * i; f2[3 * x + 1] = i * u; f2[3 * x + 2] = i * v;
            }
        }
    });
    cv::Mat M1 = box(F1), M2 = box(F2);

    // Per-window linear model chroma = a*I + b, packed as (aU, aV, bU, bV).
    const float eps = prm.eps;
    cv::Mat AB(lo, CV_32FC4);
    cv::parallel_for_(cv::Range(0, lo.height), [&](const cv::Range &r) {
        for (int y = r.start; y < r.end; ++y) {
            const float *m1 = M1.ptr<float>(y), *m2 = M2.ptr<float>(y);
            float *ab = AB.ptr<float>(y);
            for (int x = 0; x < lo.width; ++x) {
                float mi = m1[3 * x], mu = m1[3 * x + 1], mv = m1[3 * x + 2];
                float inv = 1.f / (m2[3 * x] - mi * mi + eps);
                float au = (m2[3 * x + 1] - mi * mu) * inv;
                float av = (m2[3 * x + 2] - mi * mv) * inv;
                ab[4 * x]     = au;
                ab[4 * x + 1] = av;
                ab[4 * x + 2] = mu - au * mi;
                ab[4 * x + 3] = mv - av * mi;
            }
        }
    });

    // Average overlapping windows' models, then upsample them to full res.
    cv::Mat ABf;
    cv::resize(box(AB), ABf, Y.size(), 0, 0, cv::INTER_LINEAR);

    cv::Mat bgr(Y.size(), CV_8UC3);
    cv::parallel_for_(cv::Range(0, Y.rows), [&](const cv::Range &r) {
        for (int y = r.start; y < r.end; ++y) {
            const uint8_t *py = Y.ptr<uint8_t>(y);
            const float *ab   = ABf.ptr<float>(y);
            uint8_t *out      = bgr.ptr<uint8_t>(y);
            for (int x = 0; x < Y.cols; ++x) {
                float yv = py[x];
                float c = 1.164383f * (yv - 16.f);
                float d = ab[4 * x]     * yv + ab[4 * x + 2] - 128.f;  // Cb
                float e = ab[4 * x + 1] * yv + ab[4 * x + 3] - 128.f;  // Cr
                out[3 * x + 0] = cv::saturate_cast<uint8_t>(c + 2.017232f * d);
                out[3 * x + 1] = cv::saturate_cast<uint8_t>(c - 0.391762f * d - 0.812968f * e);
                out[3 * x + 2] = cv::saturate_cast<uint8_t>(c + 1.596027f * e);
            }
        }
    });
    return bgr;
}

static inline cv::Mat convert(const cv::Mat &Y, const cv::Mat &UVlo, ChromaMode mode,
                              const GuidedChromaParams &prm) {
    if (mode == ChromaMode::Guided) return convert_guided(Y, UVlo, prm);
    return yuv_float_to_bgr(Y, upsample_bilinear(Y, UVlo));
}

} // namespace chroma_detail

// NV12: w*h Y plane followed by interleaved (U,V) plane of (w/2)x(h/2).
static inline cv::Mat nv12_to_bgr(const uint8_t *data, int w, int h, ChromaMode mode,
                                  const GuidedChromaParams &prm = GuidedChromaParams()) {
    if (mode == ChromaMode::Nearest) {
        cv::Mat bgr;
        cv::Mat nv12(h * 3 / 2, w, CV_8UC1, (void *)data);
        cv::cvtColor(nv12, bgr, cv::COLOR_YUV2BGR_NV12);
        return bgr;
    }
    cv::Mat Y(h, w, CV_8UC1, (void *)data);
    cv::Mat UV(h / 2, w / 2, CV_8UC2, (void *)(data + (size_t)w * h));
    return chroma_detail::convert(Y, UV, mode, prm);
}

// YUYV: packed Y0 U Y1 V (YVYU: Y0 V Y1 U), chroma is (w/2)xh.
static inline cv::Mat yuyv_to_bgr(const uint8_t *data, int w, int h, ChromaMode mode,
                                  bool yvyu = false,
                                  const GuidedChromaParams &prm = GuidedChromaParams()) {
    cv::Mat yuyv(h, w, CV_8UC2, (void *)data);
    if (mode == ChromaMode::Nearest) {
        cv::Mat bgr;
        cv::cvtColor(yuyv, bgr, yvyu ? cv::COLOR_YUV2BGR_YVYU : cv::COLOR_YUV2BGR_YUYV);
        return bgr;
    }
    cv::Mat Y;
    cv::extractChannel(yuyv, Y, 0);
    cv::Mat quad(h, w / 2, CV_8UC4, (void *)data);  // Y0 C0 Y1 C1 per macropixel
    cv::Mat UV(h, w / 2, CV_8UC2);
    const int yuyv_map[] = {1, 0, 3, 1};
    const int yvyu_map[] = {3, 0, 1, 1};
    cv::mixChannels(&quad, 1, &UV, 1, yvyu ? yvyu_map : yuyv_map, 2);
    return chroma_detail::convert(Y, UV, mode, prm);
}
