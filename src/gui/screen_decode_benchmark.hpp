/// @file Progress screen for the G-code decode benchmark (experiment).
///
/// A GUI-owned screen that displays the benchmark's live progress. It only
/// READS shared state written by the benchmark task (see decode_benchmark.hpp)
/// and renders it on the display task — no cross-task drawing.
#pragma once

#include "gui.hpp"
#include "screen.hpp"

class ScreenDecodeBenchmark : public screen_t {
    window_text_t text_title;
    window_text_t text_file;
    window_text_t text_count;
    window_text_t text_eta;
    WindowProgressBar progress;

    // Persistent buffers backing the MakeRAM text views (must outlive draws).
    char file_buffer[96] = {};
    char count_buffer[32] = {};
    char eta_buffer[40] = {};

    // Last-rendered values, so widgets are re-set (and invalidated) only on
    // change — keeps polling cheap.
    uint16_t last_done = 0xffff;
    uint16_t last_total = 0xffff;
    uint32_t last_elapsed_s = 0xffffffff;
    bool last_finished = false;
    char last_file[96] = {};

public:
    ScreenDecodeBenchmark();

    /// GUI boot predicate: show this screen when a benchmark plan is present
    /// on the USB stick (analogous to ScreenCrashDump::should_show()).
    static bool should_show();

protected:
    virtual void windowEvent(window_t *sender, GUI_event_t event, void *param) override;

private:
    void refresh();
};
