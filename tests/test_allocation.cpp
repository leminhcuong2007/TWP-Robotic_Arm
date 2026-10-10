// Real-time check: the hot paths (FK, Jacobian, numerical IK) must not touch the heap.
// Global operator new is replaced with a counting version. Counting is enabled
// only inside the measured loops, so setup and reporting are not counted.
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

#include "puma/dh.hpp"
#include "puma/ik_analytic.hpp"
#include "puma/ik_numeric.hpp"
#include "puma/jacobian.hpp"
#include "puma/kinematics.hpp"
#include "puma/types.hpp"

namespace {
bool g_counting = false;
long g_allocs = 0;
}  // namespace

void* operator new(std::size_t n) {
    if (g_counting) ++g_allocs;
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t n) {
    if (g_counting) ++g_allocs;
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

constexpr int N = 200;

// Fixed, spread-out joint vectors inside the limits, built without allocation.
puma::JointVector sampleQ(int k) {
    puma::JointVector q;
    for (int i = 0; i < 6; ++i) {
        const double lo = puma::PUMA560_DH[i].qmin, hi = puma::PUMA560_DH[i].qmax;
        const double t = std::fmod((k + 1) * (0.618033988749 + 0.37 * i), 1.0);
        q(i) = lo + t * (hi - lo);
    }
    return q;
}

}  // namespace

int main() {
    static std::array<puma::JointVector, N> qs;
    static std::array<Eigen::Matrix4d, N> targets;
    for (int k = 0; k < N; ++k) {
        qs[k] = sampleQ(k);
        targets[k] = puma::forward(qs[k]);
    }

    // Warm up once, so any one-time initialization is not counted.
    volatile double sink = 0.0;
    sink = sink + puma::forward(qs[0])(0, 0);
    sink = sink + puma::geometricJacobian(qs[0])(0, 0);
    sink = sink + puma::solveNumericIK(targets[0], qs[1]).has_value();

    // Self-test: prove the counter is live. A heap allocation must be counted.
    // The volatile size stops the compiler from removing the allocation.
    volatile std::size_t n_volatile = 64;
    g_allocs = 0;
    g_counting = true;
    {
        std::vector<int> probe(static_cast<std::size_t>(n_volatile));
        sink = sink + probe[0];
    }
    g_counting = false;
    const bool hook_live = g_allocs > 0;
    std::printf("[%s] allocation_counter_is_live (counted %ld)\n",
                hook_live ? "PASS" : "FAIL", g_allocs);

    int failed = hook_live ? 0 : 1;

    // Forward kinematics.
    g_allocs = 0;
    g_counting = true;
    for (int k = 0; k < N; ++k) sink = sink + puma::forward(qs[k])(0, 3);
    g_counting = false;
    std::printf("[%s] forward_no_heap (allocations %ld)\n",
                g_allocs == 0 ? "PASS" : "FAIL", g_allocs);
    failed += (g_allocs != 0);

    // Jacobian.
    g_allocs = 0;
    g_counting = true;
    for (int k = 0; k < N; ++k) sink = sink + puma::geometricJacobian(qs[k])(0, 0);
    g_counting = false;
    std::printf("[%s] jacobian_no_heap (allocations %ld)\n",
                g_allocs == 0 ? "PASS" : "FAIL", g_allocs);
    failed += (g_allocs != 0);

    // Numerical IK, including the random-restart path.
    g_allocs = 0;
    g_counting = true;
    for (int k = 0; k < N; ++k) {
        const auto sol = puma::solveNumericIK(targets[k], qs[(k + 7) % N]);
        sink = sink + (sol ? 1.0 : 0.0);
    }
    g_counting = false;
    std::printf("[%s] numeric_ik_no_heap (allocations %ld)\n",
                g_allocs == 0 ? "PASS" : "FAIL", g_allocs);
    failed += (g_allocs != 0);

    // Analytic IK returns std::vector, so it allocates by design. Reported, not asserted.
    g_allocs = 0;
    g_counting = true;
    for (int k = 0; k < 10; ++k) sink = sink + puma::solveAnalyticIK(targets[k]).size();
    g_counting = false;
    std::printf("[INFO] analytic_ik allocates by design (allocations %ld over 10 solves)\n",
                g_allocs);

    std::printf("\n%s (%d failed)\n", failed == 0 ? "ALL PASS" : "FAILURES", failed);
    return failed == 0 ? 0 : 1;
}
