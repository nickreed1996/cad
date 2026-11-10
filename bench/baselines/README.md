# Benchmark baselines

Each CSV file here is the stdout of `cad_bench` (bench/cad_bench.cpp, T-027) from the release preset,
named `<date>-<machine>.csv`. Columns: benchmark name, samples, then min, median, mean and max
seconds **per call of the benchmark body** (a body may do many operations: the orient2d/orient3d
bodies evaluate 1024 predicates per call). The median is the number to compare.

To compare a change against a baseline, build the release preset on the same machine and run
`build/release/cad_bench > /tmp/now.csv`, then compare the median_s columns. Timings from different
machines are not comparable; add a new file for a new machine instead of replacing one.

| File | CPU | Compiler | Notes |
|---|---|---|---|
| 2026-11-09-ryzen5-7600.csv | AMD Ryzen 5 7600 (6 cores, 8 CPUs visible to the VM) | gcc 13.3.0, release preset (-O3) | M1 baseline. Recorded while two local agents were running (their containers mostly wait on the remote model server). In three runs the medians repeated within about 3%, except math/orient2d_degenerate (62-86 us) and core/parallel_reduce_1m (130-158 us), which vary more. |
