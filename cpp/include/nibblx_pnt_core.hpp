#pragma once
// nibblx_pnt_core.hpp — Zero-dependency C++20 embedded core for STM32H753VIT6 / Companion Compute
// Implements fixed-memory Maxwell div-free projection, WAIC-UP dual-mag wavelet cancellation,
// IEEE CRC32 FRAM verification, and NaN-hardened Decentralized Solution-Separation FDE.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace nibblx::pnt {

struct Mat3 {
    std::array<std::array<double, 3>, 3> m{};
};

/// IEEE 802.3 CRC32 for FM25V02A SPI FRAM warm-start weight records.
inline uint32_t crc32_ieee(const uint8_t* data, std::size_t len) noexcept {
    uint32_t crc = 0xFFFF'FFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB8'8320u & mask);
        }
    }
    return ~crc;
}

/// Maxwell divergence-free & curl-free symmetric traceless projection (arXiv:2602.13690).
inline Mat3 project_maxwell_div_free(const Mat3& g) noexcept {
    Mat3 out{};
    for (std::size_t i = 0; i < 3; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            out.m[i][j] = 0.5 * (g.m[i][j] + g.m[j][i]);
        }
    }
    const double tr3 = (out.m[0][0] + out.m[1][1] + out.m[2][2]) / 3.0;
    out.m[0][0] -= tr3;
    out.m[1][1] -= tr3;
    out.m[2][2] -= tr3;
    return out;
}

/// NASA WAIC-UP dual-magnetometer Haar-wavelet interference canceller (arXiv:2510.01417).
inline std::vector<double> waic_up_cancel(const std::vector<double>& b1,
                                          const std::vector<double>& b2) {
    const std::size_t n = (b1.size() < b2.size()) ? b1.size() : b2.size();
    std::vector<double> out(n, 0.0);
    if (n < 4) {
        for (std::size_t i = 0; i < n; ++i) out[i] = b1[i];
        return out;
    }
    const std::size_t half = (n & ~std::size_t{1}) / 2;
    constexpr double inv_sqrt2 = 0.70710678118654752440;
    double num = 0.0;
    double den = 0.0;
    for (std::size_t i = 0; i < half; ++i) {
        const double d1 = (b1[2 * i] - b1[2 * i + 1]) * inv_sqrt2;
        const double d2 = (b2[2 * i] - b2[2 * i + 1]) * inv_sqrt2;
        const double diff = d2 - d1;
        num += d2 * diff;
        den += d1 * diff;
    }
    double k_est = 1.0;
    if (std::fabs(den) > 1e-9) {
        k_est = num / den;
        if (k_est < 0.05) k_est = 0.05;
        if (k_est > 20.0) k_est = 20.0;
    }
    if (std::fabs(k_est - 1.0) > 0.05) {
        const double inv = 1.0 / (k_est - 1.0);
        for (std::size_t i = 0; i < n; ++i) {
            out[i] = (k_est * b1[i] - b2[i]) * inv;
        }
    } else {
        for (std::size_t i = 0; i < n; ++i) out[i] = 0.5 * (b1[i] + b2[i]);
    }
    return out;
}

struct SubFilter2D {
    double x{0.0};
    double y{0.0};
    double var{1.0};
    bool excluded{false};
};

struct FdeResult2D {
    double x{0.0};
    double y{0.0};
    double var{0.0};
    double hpl_m{0.0};
    std::size_t excluded_count{0};
};

/// Memoryless Decentralized Solution-Separation FDE with NaN/Inf sanitization.
inline FdeResult2D evaluate_fde_snapshot(std::vector<SubFilter2D>& filters,
                                         double chi2_thresh = 9.21) {
    // Bit-level hygiene: quarantine any corrupted non-finite or non-positive variance subfilter
    for (auto& sf : filters) {
        if (!std::isfinite(sf.x) || !std::isfinite(sf.y) || !std::isfinite(sf.var) || sf.var <= 0.0) {
            sf.excluded = true;
        }
    }

    auto fuse = [&](int skip_idx, double& fx, double& fy, double& fvar) -> bool {
        double wsum = 0.0, xs = 0.0, ys = 0.0;
        for (int i = 0; i < static_cast<int>(filters.size()); ++i) {
            if (i == skip_idx || filters[i].excluded) continue;
            const double w = 1.0 / (filters[i].var > 1e-4 ? filters[i].var : 1e-4);
            wsum += w;
            xs += w * filters[i].x;
            ys += w * filters[i].y;
        }
        if (wsum <= 0.0) return false;
        fx = xs / wsum;
        fy = ys / wsum;
        fvar = 1.0 / wsum;
        return true;
    };

    while (true) {
        int active = 0;
        for (const auto& sf : filters) if (!sf.excluded) ++active;
        if (active < 3) break;
        int worst_idx = -1;
        double worst_stat = chi2_thresh;
        for (int i = 0; i < static_cast<int>(filters.size()); ++i) {
            if (filters[i].excluded) continue;
            double sx = 0.0, sy = 0.0, svar = 0.0;
            if (!fuse(i, sx, sy, svar)) continue;
            const double dx = filters[i].x - sx;
            const double dy = filters[i].y - sy;
            const double stat = (dx * dx + dy * dy) / (filters[i].var + svar);
            if (stat > worst_stat) {
                worst_stat = stat;
                worst_idx = i;
            }
        }
        if (worst_idx >= 0) {
            filters[worst_idx].excluded = true;
        } else {
            break;
        }
    }

    FdeResult2D res{};
    fuse(-1, res.x, res.y, res.var);
    res.hpl_m = 5.33 * std::sqrt(2.0 * res.var);
    for (const auto& sf : filters) if (sf.excluded) ++res.excluded_count;
    return res;
}

}  // namespace nibblx::pnt
