#include "nibblx_pnt_core.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

int main() {
    using namespace nibblx::pnt;

    // 1. CRC32 check ("123456789" -> 0xCBF43926)
    const uint8_t test_vec[9] = {'1','2','3','4','5','6','7','8','9'};
    assert(crc32_ieee(test_vec, 9) == 0xCBF43926u);

    // 2. Maxwell divergence-free projection
    Mat3 g{{{{1.25, -0.40, 0.31}, {-0.50, -0.80, 0.52}, {0.29, 0.58, -0.30}}}};
    Mat3 p = project_maxwell_div_free(g);
    assert(std::fabs(p.m[0][0] + p.m[1][1] + p.m[2][2]) < 1e-12);
    assert(std::fabs(p.m[0][1] - p.m[1][0]) < 1e-12);

    // 3. WAIC-UP dual-mag cancellation
    std::vector<double> b1(256), b2(256), truth(256);
    for (std::size_t i = 0; i < 256; ++i) {
        double t = static_cast<double>(i) * 0.05;
        double amb = 120.0 * std::sin(0.05 * t);
        double esc = 350.0 * std::sin(3.7 * t);
        truth[i] = amb;
        b1[i] = amb + esc;
        b2[i] = amb + 0.35 * esc;
    }
    auto clean = waic_up_cancel(b1, b2);
    double sq = 0.0;
    for (std::size_t i = 0; i < 256; ++i) sq += (clean[i] - truth[i]) * (clean[i] - truth[i]);
    double rmse = std::sqrt(sq / 256.0);
    assert(rmse < 1.0);

    // 4. Decentralized FDE spoofing exclusion
    std::vector<SubFilter2D> filters = {
        {101.0, 199.0, 225.0, false},
        {99.5, 200.5, 144.0, false},
        {100.1, 199.9, 4.0, false},
        {850.0, -350.0, 64.0, false}, // spoofed!
    };
    auto res = evaluate_fde_snapshot(filters);
    assert(res.excluded_count == 1);
    assert(filters[3].excluded);
    assert(std::hypot(res.x - 100.0, res.y - 200.0) < 3.0);

    // 5. Bit-level NaN/Inf sanitization in C++20 FDE
    std::vector<SubFilter2D> nan_filters = {
        {100.0, 200.0, 4.0, false},
        {100.2, 199.8, 4.0, false},
        {std::numeric_limits<double>::quiet_NaN(), 200.0, 1.0, false},
        {100.0, std::numeric_limits<double>::infinity(), 1.0, false},
    };
    auto nan_res = evaluate_fde_snapshot(nan_filters);
    assert(nan_res.excluded_count == 2);
    assert(std::isfinite(nan_res.x) && std::isfinite(nan_res.y) && std::isfinite(nan_res.hpl_m));
    assert(std::hypot(nan_res.x - 100.1, nan_res.y - 199.9) < 0.2);

    std::cout << "C++20 nibblx_pnt_core ASan/UBSan tests: 5/5 PASS (WAIC-UP RMSE="
              << rmse << " nT, FDE HPL=" << res.hpl_m << " m)\n";
    return 0;
}
