/// @file See screen_decode_benchmark.hpp.
#include "screen_decode_benchmark.hpp"

#include "ScreenHandler.hpp"
#include <guiconfig/guiconfig.h>
#include <buddy/decode_benchmark.hpp>

#include <cstdio>
#include <cstring>

namespace {
#if HAS_MINI_DISPLAY()
constexpr int MARGIN_X = 8;
constexpr int TITLE_Y = 24;
constexpr int FILE_Y = 60;
constexpr int COUNT_Y = 100;
constexpr int ETA_Y = 130;
constexpr int BAR_X = 16;
constexpr int BAR_Y = 170;
constexpr int BAR_W = 206;
constexpr int BAR_H = 14;
#else // large display
constexpr int MARGIN_X = 20;
constexpr int TITLE_Y = 40;
constexpr int FILE_Y = 100;
constexpr int COUNT_Y = 150;
constexpr int ETA_Y = 190;
constexpr int BAR_X = 40;
constexpr int BAR_Y = 240;
constexpr int BAR_W = 400;
constexpr int BAR_H = 16;
#endif

constexpr int LINE_H = 30;
} // namespace

ScreenDecodeBenchmark::ScreenDecodeBenchmark()
    : screen_t()
    , text_title(this, Rect16(MARGIN_X, TITLE_Y, GuiDefaults::ScreenWidth - 2 * MARGIN_X, LINE_H),
          is_multiline::no)
    , text_file(this, Rect16(MARGIN_X, FILE_Y, GuiDefaults::ScreenWidth - 2 * MARGIN_X, LINE_H),
          is_multiline::no)
    , text_count(this, Rect16(MARGIN_X, COUNT_Y, GuiDefaults::ScreenWidth - 2 * MARGIN_X, LINE_H),
          is_multiline::no)
    , text_eta(this, Rect16(MARGIN_X, ETA_Y, GuiDefaults::ScreenWidth - 2 * MARGIN_X, LINE_H),
          is_multiline::no)
    , progress(this, Rect16(BAR_X, BAR_Y, BAR_W, BAR_H), COLOR_ORANGE, COLOR_GRAY) {
    ClrMenuTimeoutClose();

    text_title.SetAlignment(Align_t::Center());
    text_title.SetText(string_view_utf8::MakeCPUFLASH(reinterpret_cast<const uint8_t *>("Decode benchmark")));

    text_file.set_font(Font::small);
    text_file.SetAlignment(Align_t::Center());
    text_count.SetAlignment(Align_t::Center());
    text_eta.SetAlignment(Align_t::Center());

    refresh();
}

bool ScreenDecodeBenchmark::should_show() {
    return decode_benchmark_plan_present();
}

void ScreenDecodeBenchmark::windowEvent(window_t *sender, GUI_event_t event, void *param) {
    switch (event) {
    case GUI_event_t::LOOP:
        refresh();
        break;
    case GUI_event_t::CLICK:
        // Give the user a way out: an encoder click closes the screen and
        // returns to home. Without this the screen is a dead-end (all child
        // widgets are non-interactive and the menu timeout is off). Mirrors
        // screen_messages_data_t, which closes the same way.
        Screens::Access()->Close();
        break;
    default:
        screen_t::windowEvent(sender, event, param);
        break;
    }
}

void ScreenDecodeBenchmark::refresh() {
    const DecodeBenchmarkProgress p = decode_benchmark_progress_get();

    // Current file (mutex-guarded copy).
    char file[96];
    decode_benchmark_current_file(file, sizeof file);
    if (strcmp(file, last_file) != 0) {
        strlcpy(last_file, file, sizeof last_file);
        snprintf(file_buffer, sizeof file_buffer, "%s", file[0] ? file : "starting...");
        text_file.SetText(string_view_utf8::MakeRAM(file_buffer));
        text_file.Invalidate();
    }

    // Count + progress bar. Also react to the finished transition, which can
    // arrive without done/total changing (the final publish only flips the
    // flag), so the bar and DONE label still update.
    if (p.done != last_done || p.total != last_total || p.finished != last_finished) {
        last_done = p.done;
        last_total = p.total;
        last_finished = p.finished;
        if (p.finished) {
            snprintf(count_buffer, sizeof count_buffer, "DONE  %u / %u", p.done, p.total);
        } else {
            snprintf(count_buffer, sizeof count_buffer, "%u / %u runs", p.done, p.total);
        }
        text_count.SetText(string_view_utf8::MakeRAM(count_buffer));
        text_count.Invalidate();
        // Force the bar full once the campaign is finished. Some runs (e.g. an
        // AES file keyed for another printer, or a zero-command file) fail and
        // are intentionally skipped, so done can be < total at completion; the
        // bar would otherwise sit at e.g. 99.3% and look stuck. finished means
        // the plan is fully processed, so 100% is correct.
        progress.set_progress_percent(
            p.finished ? 100.0f : (p.total ? (100.0f * p.done / p.total) : 0.0f));
    }

    // ETA: extrapolate from elapsed / done.
    if (p.elapsed_s != last_elapsed_s || p.done != last_done) {
        last_elapsed_s = p.elapsed_s;
        if (p.finished) {
            snprintf(eta_buffer, sizeof eta_buffer, "elapsed %um%02us",
                static_cast<unsigned>(p.elapsed_s / 60u), static_cast<unsigned>(p.elapsed_s % 60u));
        } else if (p.done > 0 && p.total > p.done) {
            const uint32_t remaining = static_cast<uint32_t>(
                (static_cast<uint64_t>(p.elapsed_s) * (p.total - p.done)) / p.done);
            snprintf(eta_buffer, sizeof eta_buffer, "~%um%02us remaining",
                static_cast<unsigned>(remaining / 60u), static_cast<unsigned>(remaining % 60u));
        } else {
            snprintf(eta_buffer, sizeof eta_buffer, "estimating...");
        }
        text_eta.SetText(string_view_utf8::MakeRAM(eta_buffer));
        text_eta.Invalidate();
    }
}
