/// @file Decode benchmark task - see decode_benchmark.hpp.
#include "decode_benchmark.hpp"

#include <cmsis_os.h> // pulls in CMSIS core (DWT)
#include <FreeRTOS.h>
#include <task.h>

#include <gcode/gcode_reader_any.hpp>
#include <config_store/store_instance.hpp>
#include <logging/log.hpp>
#include <freertos/mutex.hpp>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <mutex>

LOG_COMPONENT_DEF(DecodeBenchmark, logging::Severity::info);

// The display task. We suspend it for the duration of each measured pass so
// GUI rendering (which runs at a higher priority than this task) cannot
// preempt the DWT-timed getc loop and inflate cycles_total. Suspending the
// display task is the established pattern in this codebase (see
// led_manager.cpp / power_panic.cpp).
extern osThreadId displayTaskHandle;

volatile bool decode_benchmark_io_timing = false;
volatile uint64_t decode_benchmark_io_cycles = 0;

namespace {
/// Handle of the benchmark task. Set once at spawn, read by the FatFS read
/// handler to scope I/O timing to this task's own reads.
TaskHandle_t bench_task_handle = nullptr;

// --- Progress state, read by the GUI screen ------------------------------
// The numbers are carried in two 32-bit atomics, each guaranteed lock-free on
// the Cortex-M4, so the GUI can read them without a lock:
//   counts  = (done << 16) | total
//   elapsed = elapsed_s with the top two bits used as active/finished flags
// The filename can't fit an atomic, so it is guarded by a mutex; it is only
// written between measured passes, so contention is negligible.
static_assert(std::atomic<uint32_t>::is_always_lock_free);
std::atomic<uint32_t> bench_counts { 0 };
std::atomic<uint32_t> bench_elapsed_flags { 0 };

// Set true by the bench task once it has actually opened the plan file. The
// GUI cannot detect the plan itself at boot: the screen is created early in
// gui_run(), long before the USB stick is mounted (the mount happens
// asynchronously on the USB HOST_USER_CLASS_ACTIVE callback), so a boot-time
// fopen("/usb/...") would return null and the screen would never appear. The
// bench task waits for the mount and publishes this flag instead.
std::atomic<bool> bench_plan_present_flag { false };

constexpr uint32_t FLAG_ACTIVE = 1u << 31;
constexpr uint32_t FLAG_FINISHED = 1u << 30;
constexpr uint32_t ELAPSED_MASK = (1u << 30) - 1;

freertos::Mutex bench_file_mutex;
char bench_current_file[96] = {}; // guarded by bench_file_mutex

uint32_t bench_start_tick_ms = 0; // set when the first run begins

void progress_set(uint16_t done, uint16_t total, bool active, bool finished) {
    const uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
    const uint32_t elapsed_s = bench_start_tick_ms ? (now - bench_start_tick_ms) / 1000u : 0u;
    bench_counts.store((static_cast<uint32_t>(done) << 16) | total);
    bench_elapsed_flags.store((elapsed_s & ELAPSED_MASK)
        | (active ? FLAG_ACTIVE : 0u)
        | (finished ? FLAG_FINISHED : 0u));
}

void progress_set_file(const char *name) {
    std::lock_guard lock(bench_file_mutex);
    strlcpy(bench_current_file, name, sizeof bench_current_file);
}
} // namespace

DecodeBenchmarkProgress decode_benchmark_progress_get() {
    const uint32_t counts = bench_counts.load();
    const uint32_t ef = bench_elapsed_flags.load();
    DecodeBenchmarkProgress p;
    p.done = static_cast<uint16_t>(counts >> 16);
    p.total = static_cast<uint16_t>(counts & 0xffff);
    p.elapsed_s = ef & ELAPSED_MASK;
    p.active = (ef & FLAG_ACTIVE) != 0;
    p.finished = (ef & FLAG_FINISHED) != 0;
    return p;
}

size_t decode_benchmark_current_file(char *out, size_t out_size) {
    if (out_size == 0) {
        return 0;
    }
    std::lock_guard lock(bench_file_mutex);
    strlcpy(out, bench_current_file, out_size);
    return strlen(out);
}

bool decode_benchmark_plan_present() {
    // Reads the flag the bench task sets once it has opened the plan file.
    // Does NOT fopen here: at boot the USB volume is not yet mounted, so a
    // direct fopen would spuriously report "no plan" (see the flag's comment).
    return bench_plan_present_flag.load();
}

extern "C" uint32_t decode_benchmark_now() {
    return DWT->CYCCNT;
}

extern "C" int decode_benchmark_is_bench_task() {
    return (bench_task_handle != nullptr) && (xTaskGetCurrentTaskHandle() == bench_task_handle);
}

namespace {

constexpr const char *PLAN_PATH = "/usb/bench_plan.txt";
constexpr const char *RESULTS_PATH = "/usb/bench_results.csv";
constexpr const char *FINISHED_PATH = "/usb/bench_finished.txt";
constexpr int STARTUP_WINDOW_S = 240; ///< how long to wait for the plan file
/// Distinct (file, crc) pairs the rep counter can track. The full campaign
/// is at most 27 files x 2 crc = 54; sized well above with a runtime guard.
constexpr size_t MAX_RUN_KINDS = 128;

struct PassResult {
    uint32_t commands = 0;
    uint64_t cycles_total = 0;
    uint64_t cycles_io = 0;
    bool ok = false;
};

/// Per-(file, crc) state for the CSV rep column and content-based
/// crash-resume. `recorded` is how many rows already exist for this cell
/// (seeded from the CSV at startup). `done` counts rows for this cell that
/// are valid so far, starting from `recorded` and incremented once per
/// successful pass this session; it is used both to skip already-recorded
/// runs (skip while done < recorded) and as the rep number of a new row.
/// Because only *successful* passes advance `done`, a failed run writes no
/// row and is retried on the next boot, and rep numbers stay contiguous.
struct CellState {
    char file[96] = {};
    int crc = 0;
    uint32_t recorded = 0; ///< rows already in the CSV at startup
    uint32_t done = 0; ///< valid rows for this cell so far (>= recorded)
    uint32_t seen = 0; ///< plan lines reached for this cell this session
};
CellState cells[MAX_RUN_KINDS];

CellState *find_or_add_cell(const char *file, int crc) {
    for (auto &c : cells) {
        if (c.file[0] == '\0') {
            strlcpy(c.file, file, sizeof c.file);
            c.crc = crc;
            return &c;
        }
        if (c.crc == crc && strcmp(c.file, file) == 0) {
            return &c;
        }
    }
    // More than MAX_RUN_KINDS distinct cells: cannot track resume/rep state
    // for this cell. The analysis does not depend on the rep column, but
    // resume correctness would be compromised, so log it loudly.
    log_error(DecodeBenchmark, "decode_benchmark: cell table full (>%u cells)", (unsigned)MAX_RUN_KINDS);
    return nullptr;
}

/// Streams the whole file through the reader, timing each line with the
/// DWT cycle counter. Only the getc loop is timed: stream start (and its
/// CRC pre-scan / asymmetric decryption setup) stays outside the measured
/// region, matching the experiment's steady-state boundary.
PassResult run_pass(const char *path) {
    PassResult res;
    AnyGcodeFormatReader reader(path);
    if (!reader.is_open()) {
        return res;
    }
    // For encrypted files this performs the one-time identity / key-block
    // processing (asymmetric crypto, allowed to be slow before a print).
    // Harmless for plain files. Intentionally outside the measured region.
    // A false here (e.g. an AES file keyed for another printer) leaves
    // res.ok == false, so the caller does not record the pass and it is
    // retried on the next run rather than burned.
    if (!reader->valid_for_print(true)) {
        return res;
    }
    if (reader->stream_gcode_start(0) != IGcodeReader::Result_t::RESULT_OK) {
        return res;
    }

    decode_benchmark_io_cycles = 0;
    decode_benchmark_io_timing = true;

    // Suspend the display task for the whole measured stream so GUI rendering
    // (higher priority than this task) cannot preempt the DWT-timed getc loop
    // and bill its cycles into cycles_total. The screen updates only between
    // passes anyway, so freezing it during a pass is invisible to the user and
    // keeps the screen out of the counted time, as required. Must be resumed on
    // every exit path below.
    if (displayTaskHandle) {
        osThreadSuspend(displayTaskHandle);
    }

    bool eof = false;
    while (!eof) {
        char first = 0;
        uint32_t len = 0;
        const uint32_t t0 = DWT->CYCCNT;
        while (true) {
            char c;
            const auto r = reader->stream_getc(c);
            if (r == IGcodeReader::Result_t::RESULT_EOF) {
                eof = true;
                break;
            }
            if (r != IGcodeReader::Result_t::RESULT_OK) {
                decode_benchmark_io_timing = false;
                if (displayTaskHandle) {
                    osThreadResume(displayTaskHandle);
                }
                return res; // ok stays false -> pass not recorded, will retry
            }
            if (c == '\n') {
                break;
            }
            if (len == 0) {
                first = c;
            }
            ++len;
        }
        res.cycles_total += static_cast<uint32_t>(DWT->CYCCNT - t0);
        if (len > 0 && first != ';') {
            ++res.commands;
        }
    }

    decode_benchmark_io_timing = false;
    if (displayTaskHandle) {
        osThreadResume(displayTaskHandle);
    }
    // cycles_io is accumulated only for this task's reads, so it should be a
    // subset of cycles_total. Clamp defensively so a stray edge case can
    // never produce io > total (which the analyzer would otherwise reject).
    const uint64_t io = decode_benchmark_io_cycles; // read volatile once
    res.cycles_io = std::min<uint64_t>(io, res.cycles_total);
    // A run with zero commands is a failure (empty/unreadable file); do not
    // mark it ok, so it is retried rather than recorded as a zero row.
    res.ok = (res.commands > 0);
    return res;
}

/// Formats a uint64_t as decimal into `buf` (which must hold at least 21
/// bytes: 20 digits for UINT64_MAX plus a NUL) and returns `buf`. Hand-rolled
/// because this firmware's fprintf/sprintf(FILE*) route to newlib-nano, whose
/// reduced printf does NOT support the `ll` length modifier — `%llu` there
/// prints the literal "lu" instead of digits. (The bundled long-long-capable
/// printf is only defsym-aliased onto snprintf/printf, not fprintf; see
/// lib/AddPrintf.cmake.) So the 64-bit CSV fields are formatted by hand and
/// the format string below uses only nano-safe conversions.
const char *u64_to_dec(uint64_t v, char *buf) {
    char tmp[21];
    int i = 0;
    do {
        tmp[i++] = static_cast<char>('0' + (v % 10u));
        v /= 10u;
    } while (v != 0);
    int j = 0;
    while (i > 0) {
        buf[j++] = tmp[--i];
    }
    buf[j] = '\0';
    return buf;
}

/// Parses a run of decimal digits at *pp into *out, advancing *pp past them.
/// Returns false if no digit is present. Mirrors u64_to_dec so the CSV
/// round-trips without relying on newlib-nano's missing `%llu` scanf support.
bool parse_u64(const char **pp, uint64_t *out) {
    const char *p = *pp;
    if (*p < '0' || *p > '9') {
        return false;
    }
    uint64_t v = 0;
    while (*p >= '0' && *p <= '9') {
        v = v * 10u + static_cast<uint64_t>(*p - '0');
        ++p;
    }
    *pp = p;
    *out = v;
    return true;
}

/// A results line is "complete" only if it is newline-terminated and all six
/// fields parse. A torn final line from a power cut fails this and is not
/// counted, so the interrupted run is retried. The two 64-bit cycle fields are
/// parsed by hand (see u64_to_dec) because newlib-nano's sscanf cannot read
/// `%llu`; only the first four fields go through sscanf.
bool parse_result_line(const char *line, bool has_newline, char *file_out, int *crc_out) {
    if (!has_newline) {
        return false;
    }
    unsigned rep, commands;
    if (sscanf(line, "%95[^,],%d,%u,%u", file_out, crc_out, &rep, &commands) != 4) {
        return false;
    }
    // Walk past the first four comma-separated fields to reach cycles_total,
    // rather than %n (avoids relying on newlib-nano's scanf %n support).
    const char *p = line;
    for (int commas = 0; commas < 4; ++commas) {
        p = strchr(p, ',');
        if (p == nullptr) {
            return false;
        }
        ++p;
    }
    uint64_t total, io;
    if (!parse_u64(&p, &total)) {
        return false;
    }
    if (*p++ != ',') {
        return false;
    }
    if (!parse_u64(&p, &io)) {
        return false;
    }
    // Must terminate cleanly right after cycles_io (optional CR then LF).
    if (*p == '\r') {
        ++p;
    }
    return *p == '\n';
}

/// Seeds each cell's `recorded` count from the existing results CSV, so a
/// resumed campaign knows how many valid rows each cell already has. Only
/// newline-terminated, fully-parsing rows are counted, so a torn final line
/// from a power cut is ignored (its run is retried).
void scan_existing_results() {
    FILE *f = fopen(RESULTS_PATH, "r");
    if (!f) {
        return;
    }
    char line[192];
    while (fgets(line, sizeof line, f)) {
        const bool has_newline = strchr(line, '\n') != nullptr;
        if (strncmp(line, "file,", 5) == 0) {
            continue; // header
        }
        char file[96];
        int crc;
        if (parse_result_line(line, has_newline, file, &crc)) {
            if (CellState *c = find_or_add_cell(file, crc)) {
                ++c->recorded;
                c->done = c->recorded;
            }
        }
    }
    fclose(f);
}

void append_result(const char *file, int crc, uint32_t rep, const PassResult &r) {
    FILE *f = fopen(RESULTS_PATH, "a");
    if (!f) {
        return;
    }
    if (ftell(f) == 0) {
        fprintf(f, "file,crc,rep,commands,cycles_total,cycles_io\n");
    }
    // cycles_total/cycles_io are 64-bit and must be formatted by hand:
    // fprintf() here routes to newlib-nano, which prints "%llu" as the literal
    // "lu" (no long-long support). See u64_to_dec.
    char total_buf[21];
    char io_buf[21];
    fprintf(f, "%s,%d,%lu,%lu,%s,%s\n",
        file, crc, static_cast<unsigned long>(rep),
        static_cast<unsigned long>(r.commands),
        u64_to_dec(r.cycles_total, total_buf),
        u64_to_dec(r.cycles_io, io_buf));
    fclose(f); // per-row close = flushed to the stick, crash-safe
}

/// Counts the runs (non-comment lines) in the plan, for the progress
/// denominator and ETA.
uint16_t count_plan_runs() {
    FILE *f = fopen(PLAN_PATH, "r");
    if (!f) {
        return 0;
    }
    uint16_t n = 0;
    char line[192];
    while (fgets(line, sizeof line, f)) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') {
            continue;
        }
        char file[96];
        int crc;
        if (sscanf(line, "%95s %d", file, &crc) == 2) {
            ++n;
        }
    }
    fclose(f);
    return n;
}

void bench_task(void *) {
    // Wait for USB + plan file; leave quietly if this is a normal boot.
    FILE *plan = nullptr;
    for (int i = 0; i < STARTUP_WINDOW_S && !plan; ++i) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        plan = fopen(PLAN_PATH, "r");
    }
    if (!plan) {
        vTaskDelete(nullptr);
        return;
    }

    // Plan opened: the USB stick is mounted and a campaign is queued. Publish
    // this so the GUI screen (which could not see the plan at boot, before the
    // async mount) knows to show itself on its next poll.
    bench_plan_present_flag.store(true);

    // Snapshot the user's CRC-verification setting so it can be restored;
    // the benchmark toggles it per run.
    const bool saved_verify_gcode = config_store().verify_gcode.get();

    scan_existing_results();

    const uint16_t total_runs = count_plan_runs();
    uint16_t done_runs = 0;
    bench_start_tick_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    progress_set(0, total_runs, true, false);

    char line[192];
    while (fgets(line, sizeof line, plan)) {
        if (line[0] == '#' || line[0] == '\n' || line[0] == '\r') {
            continue;
        }
        char file[96];
        int crc;
        if (sscanf(line, "%95s %d", file, &crc) != 2) {
            continue;
        }

        CellState *cell = find_or_add_cell(file, crc);
        if (cell == nullptr) {
            continue; // table full; already logged
        }

        // Content-based resume, position-independent. `seen` counts how many
        // plan lines for this cell we have reached this session. The first
        // `recorded` of them were already written in a previous run, so skip
        // them. A failed run earlier in the plan writes no row but does not
        // change any other cell's `recorded`, so it cannot shift another
        // cell's skip window and drop a good run.
        ++cell->seen;
        if (cell->seen <= cell->recorded) {
            // Already recorded before a reboot; counts toward progress so the
            // ETA and bar reflect resumed campaigns correctly.
            ++done_runs;
            progress_set(done_runs, total_runs, true, false);
            continue;
        }

        progress_set_file(file);

        config_store().verify_gcode.set(crc != 0);

        char path[128];
        if (file[0] == '/') {
            strlcpy(path, file, sizeof path);
        } else {
            snprintf(path, sizeof path, "/usb/%s", file);
        }

        const PassResult r = run_pass(path);
        if (!r.ok) {
            // Failed pass (unreadable / wrong-key AES / zero commands): do
            // not record it. `seen` is intentionally NOT rolled back — this
            // plan line has been attempted; the cell's next plan line will
            // be its retry. `done` is unchanged, so rep numbers stay
            // contiguous over successful rows.
            log_warning(DecodeBenchmark, "decode_benchmark: pass failed, will retry: %s crc=%d", file, crc);
            continue;
        }
        append_result(file, crc, ++cell->done, r);
        ++done_runs;
        progress_set(done_runs, total_runs, true, false);
    }
    fclose(plan);

    // Restore the user's setting.
    config_store().verify_gcode.set(saved_verify_gcode);

    progress_set(done_runs, total_runs, false, true);

    if (FILE *f = fopen(FINISHED_PATH, "w")) {
        fprintf(f, "done\n");
        fclose(f);
    }
    vTaskDelete(nullptr);
}

} // namespace

void decode_benchmark_init() {
    xTaskCreate(bench_task, "dec_bench", 4096 /* words */, nullptr, tskIDLE_PRIORITY + 2, &bench_task_handle);
}
