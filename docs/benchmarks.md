# Benchmark baselines

Run by the `benchmarks` CI job on `ubuntu-24.04`, Release build, Google Benchmark v1.8.3.
Results are in the `benchmark-results` artifact (`bench.json`) of each run.

These are baselines for spotting large regressions, not hard limits. Shared CI runners
vary by 10 to 30 percent between runs, so compare trends across several runs.

| Benchmark | Time per call | Notes |
|---|---|---|
| BM_Forward | (fill in) | forward kinematics, 6 frames |
| BM_Jacobian | (fill in) | 6x6 geometric Jacobian |
| BM_NumericIK | (fill in) | damped least squares with restarts |
| BM_AnalyticIK | (fill in) | returns std::vector, allocates |
| BM_ClearanceQuery | (fill in) | 6 capsules, 1 sphere, 1 box |
| BM_SegmentBoxDistance | (fill in) | ternary search, 200 iterations |

Recorded from run: (fill in the Actions run number)
