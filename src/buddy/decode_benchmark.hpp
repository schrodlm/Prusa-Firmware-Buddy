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

/// --- Progress reporting for the GUI screen -------------------------------
/// The benchmark task writes its progress here between passes; the GUI-owned
/// BenchmarkScreen polls it each loop and renders. Numbers are lock-free
/// atomics; the current filename is guarded by a short mutex (updated only
/// between measured passes, never during the timed region).

/// Returns true if a benchmark plan file is present on the USB stick. Used
/// by the GUI at boot to decide whether to show the benchmark screen. Cheap
/// (a single fopen); safe to call from the GUI task.
bool decode_benchmark_plan_present();

/// Snapshot of benchmark progress for the GUI. `done`/`total` are run
/// counts; `elapsed_s` is wall-clock since the campaign started; `active`
/// is false before the first run and after completion.
///
/// This is the plain unpacked form returned to the GUI. Internally it is
/// carried in a single 32-bit atomic (done/total packed together) plus a
/// separate 32-bit atomic for elapsed/flags, both lock-free on the
/// Cortex-M4 — see decode_benchmark.cpp.
struct DecodeBenchmarkProgress {
    uint16_t done = 0;
    uint16_t total = 0;
    uint32_t elapsed_s = 0;
    bool active = false;
    bool finished = false;
};

/// Reads the current progress snapshot (lock-free numbers). GUI task only.
DecodeBenchmarkProgress decode_benchmark_progress_get();

/// Copies the current file's basename into `out` (up to `out_size`, always
/// NUL-terminated). Guarded by a mutex. Returns the length written. GUI task
/// only; safe while the bench task runs.
size_t decode_benchmark_current_file(char *out, size_t out_size);
