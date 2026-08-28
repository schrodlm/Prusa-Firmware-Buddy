/// @file Decode benchmark mode for the G-code decoding experiment.
///
/// When /usb/bench_plan.txt exists at boot, a dedicated task executes the
/// plan: for every listed (file, crc) run it streams the whole file through
/// the G-code reader (character by character, mirroring media prefetch
/// consumption), timing each line with the DWT cycle counter, and appends
/// one CSV row per pass to /usb/bench_results.csv. No print is started.
///
/// The campaign is crash-safe: completed rows already present in the
/// results CSV are skipped on reboot.
#pragma once

#include <cstdint>

/// Spawn the benchmark task. Called once from main() after the config
/// store and filesystem are up. The task deletes itself if no plan file
/// appears within the startup window.
void decode_benchmark_init();

/// True while the benchmark task is inside a measured pass. The FatFS read
/// handler accumulates its cycles into decode_benchmark_io_cycles ONLY when
/// this is true AND the read is issued from the benchmark task itself (see
/// decode_benchmark_is_bench_task) — reads from other tasks (GUI, Connect,
/// media) on the shared /usb device must not be misattributed.
extern volatile bool decode_benchmark_io_timing;
extern volatile uint64_t decode_benchmark_io_cycles;

/// DWT->CYCCNT accessor for the FatFS read handler (avoids CMSIS includes
/// in C-ish filesystem code).
extern "C" uint32_t decode_benchmark_now();

/// Returns non-zero iff the caller is running on the benchmark task. Used by
/// the FatFS read handler to scope I/O timing to the benchmark task's own
/// reads. Safe to call from any task; returns 0 before the task is spawned.
extern "C" int decode_benchmark_is_bench_task();
