// Micro-benchmarks for the hot paths. Inputs are fixed and cycled through, so
// every run measures the same work and the compiler cannot precompute results.
#include <benchmark/benchmark.h>

#include <cmath>
#include <cstddef>
#include <vector>

#include "puma/collision/capsule_checker.hpp"
#include "puma/collision/geometry.hpp"
#include "puma/dh.hpp"
#include "puma/ik_analytic.hpp"
#include "puma/ik_numeric.hpp"
#include "puma/jacobian.hpp"
#include "puma/kinematics.hpp"
#include "puma/types.hpp"

namespace {

constexpr std::size_t kCount = 256;

// Deterministic joint vectors inside the limits.
std::vector<puma::JointVector> sampleConfigs() {
    std::vector<puma::JointVector> qs;
    qs.reserve(kCount);
    for (std::size_t k = 0; k < kCount; ++k) {
        puma::JointVector q;
        for (int i = 0; i < 6; ++i) {
            const double lo = puma::PUMA560_DH[i].qmin;
            const double hi = puma::PUMA560_DH[i].qmax;
            const double t = std::fmod((static_cast<double>(k) + 1.0) * (0.618033988749 + 0.37 * i), 1.0);
            q(i) = lo + t * (hi - lo);
        }
        qs.push_back(q);
    }
    return qs;
}

void BM_Forward(benchmark::State& state) {
    const auto qs = sampleConfigs();
    std::size_t i = 0;
    for (auto _ : state) {
        const puma::Transform T = puma::forward(qs[i++ % kCount]);
        benchmark::DoNotOptimize(T);
    }
}
BENCHMARK(BM_Forward);

void BM_Jacobian(benchmark::State& state) {
    const auto qs = sampleConfigs();
    std::size_t i = 0;
    for (auto _ : state) {
        const puma::Jacobian J = puma::geometricJacobian(qs[i++ % kCount]);
        benchmark::DoNotOptimize(J);
    }
}
BENCHMARK(BM_Jacobian);

void BM_NumericIK(benchmark::State& state) {
    const auto qs = sampleConfigs();
    std::vector<puma::Transform> targets;
    for (const auto& q : qs) targets.push_back(puma::forward(q));

    std::size_t i = 0;
    std::size_t converged = 0;
    for (auto _ : state) {
        // Seed from a different configuration than the target's source.
        const auto sol = puma::solveNumericIK(targets[i % kCount], qs[(i + 7) % kCount]);
        converged += sol.has_value() ? 1 : 0;
        benchmark::DoNotOptimize(sol);
        ++i;
    }
    state.counters["converged_fraction"] =
        static_cast<double>(converged) / static_cast<double>(state.iterations());
}
BENCHMARK(BM_NumericIK);

void BM_AnalyticIK(benchmark::State& state) {
    const auto qs = sampleConfigs();
    std::vector<puma::Transform> targets;
    for (const auto& q : qs) targets.push_back(puma::forward(q));

    std::size_t i = 0;
    for (auto _ : state) {
        const auto sols = puma::solveAnalyticIK(targets[i++ % kCount]);
        benchmark::DoNotOptimize(sols);
    }
}
BENCHMARK(BM_AnalyticIK);

void BM_ClearanceQuery(benchmark::State& state) {
    const auto qs = sampleConfigs();
    puma::Box box;
    box.center = puma::Vec3(0.0, 0.4, 0.4);
    box.half_extents = puma::Vec3(0.1, 0.1, 0.3);
    const puma::CapsuleChecker checker({puma::Sphere{puma::Vec3(0.3, 0.2, 0.8), 0.05}, box});

    std::size_t i = 0;
    for (auto _ : state) {
        const double c = checker.clearance(qs[i++ % kCount]);
        benchmark::DoNotOptimize(c);
    }
}
BENCHMARK(BM_ClearanceQuery);

void BM_SegmentBoxDistance(benchmark::State& state) {
    puma::Box box;
    box.center = puma::Vec3(0.0, 0.0, 0.0);
    box.half_extents = puma::Vec3(0.2, 0.2, 0.2);

    std::vector<puma::Vec3> starts, ends;
    for (std::size_t k = 0; k < kCount; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(kCount);
        starts.emplace_back(-1.0 + 2.0 * t, 0.5, -0.3 + 0.6 * t);
        ends.emplace_back(0.7 - 1.4 * t, -0.6, 0.4 - 0.8 * t);
    }

    std::size_t i = 0;
    for (auto _ : state) {
        const double d = puma::segmentBoxDistance(starts[i % kCount], ends[i % kCount], box);
        benchmark::DoNotOptimize(d);
        ++i;
    }
}
BENCHMARK(BM_SegmentBoxDistance);

}  // namespace

BENCHMARK_MAIN();
