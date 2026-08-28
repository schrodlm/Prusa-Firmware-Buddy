/// @file Decode benchmark task - see decode_benchmark.hpp.
#include "decode_benchmark.hpp"

#include <cmsis_os.h> // pulls in CMSIS core (DWT)
#include <FreeRTOS.h>
#include <task.h>

#include <gcode/gcode_reader_any.hpp>
#include <config_store/store_instance.hpp>
#include <logging/log.hpp>

#include <algorithm>
#include <cstdio>
#include <cstring>

LOG_COMPONENT_DEF(DecodeBenchmark, logging::Severity::info);

volatile bool decode_benchmark_io_timing = false;
volatile uint64_t decode_benchmark_io_cycles = 0;

namespace {
/// Handle of the benchmark task. Set once at spawn, read by the FatFS read
/// handler to scope I/O timing to this task's own reads.
TaskHandle_t bench_task_handle = nullptr;
} // namespace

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
    uint32_t done = 0;     ///< valid rows for this cell so far (>= recorded)
    uint32_t seen = 0;     ///< plan lines reached for this cell this session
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

/// A results line is "complete" only if it is newline-terminated and all six
/// fields parse. A torn final line from a power cut fails this and is not
/// counted, so the interrupted run is retried.
bool parse_result_line(const char *line, bool has_newline, char *file_out, int *crc_out) {
    if (!has_newline) {
        return false;
    }
    unsigned rep, commands;
    unsigned long long total, io;
    return sscanf(line, "%95[^,],%d,%u,%u,%llu,%llu",
               file_out, crc_out, &rep, &commands, &total, &io)
        == 6;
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
    fprintf(f, "%s,%d,%lu,%lu,%llu,%llu\n",
        file, crc, static_cast<unsigned long>(rep),
        static_cast<unsigned long>(r.commands),
        static_cast<unsigned long long>(r.cycles_total),
        static_cast<unsigned long long>(r.cycles_io));
    fclose(f); // per-row close = flushed to the stick, crash-safe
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

    // Snapshot the user's CRC-verification setting so it can be restored;
    // the benchmark toggles it per run.
    const bool saved_verify_gcode = config_store().verify_gcode.get();

    scan_existing_results();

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
            continue; // this repetition was recorded before a reboot
        }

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
    }
    fclose(plan);

    // Restore the user's setting.
    config_store().verify_gcode.set(saved_verify_gcode);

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
