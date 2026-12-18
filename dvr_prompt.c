/*
 * dvr_prompt — signal-loss recovery DVR prompt, off-state explanation card, and replay scrub bar.
 *
 * Modes:
 *   1. Off / empty info card (when opened manually from quickbar while DVR recovery is Off or empty):
 *      explains that this is a signal-loss crash recovery buffer (last 5 / 10 / 15 s in RAM, not
 *      full-flight SD recording) and lets the pilot enable 5 s / 10 s / 15 s right away or keep it off.
 *   2. Signal-loss / picker bar: offers 5 s / 10 s / 15 s replay and Skip (auto-closes if live video
 *      returns in automatic signal-loss mode).
 *   3. Replay scrub bar: full timeline + timecode + frame counter with direct 5-way joystick control:
 *      LEFT/RIGHT = -1/+1 frame (auto-pauses for frame-perfect inspection), UP/DOWN = +1/-1 s,
 *      OK = Play/Pause, BACK = return to live.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "tg_ui.h"
#include "tg_analog_contract.h"
#include "files_lock.h"
#include "tgc.h"

#define POLL_MS 100

#define TILES 5
#define TILE_W 210
#define TILE_H 132
#define GAP 14
#define SEP 34
#define PAD 18
#define VALUE_DROP 10
#define BAR_W (TILES * TILE_W + (TILES - 1) * GAP + SEP + 2 * PAD)
#define BAR_H (TILE_H + 2 * PAD)
#define BAR_X ((TG_UI_W - BAR_W) / 2)
#define BAR_Y (TG_UI_H - BAR_H - 36)

/* Off/info card dimensions (centered, fits inside popup) */
#define CARD_W 1200
#define CARD_H 410
#define CARD_X ((TG_UI_W - CARD_W) / 2)
#define CARD_Y ((TG_UI_H - CARD_H) / 2)

#define C_BAR      0xd8101214u
#define C_BAR_EDGE 0x40ffffffu
#define C_TILE     0xff1c1f23u
#define C_TILE_ON  0xff2c3137u
#define C_FOCUS    0xffffffffu
#define C_CAPTION  0xff8e969du
#define C_VALUE    0xffffffffu
#define C_DIM      0xff5d656cu
#define C_PENDING  0xffffb020u
#define C_GOOD     0xff3ec46du
#define C_TRACK    0xff2a2f35u

enum { T_5S, T_10S, T_15S, T_ACTION, T_INFO };
static const int WIN_SECS[3] = { 5, 10, 15 };

typedef struct {
    int has_status;
    int link;
    int video;
    int dvr_cap;
    int dvr_secs;
    int dvr_replay;
    int dvr_paused;
    int dvr_pos;
    int dvr_len;
} state_t;

static char g_dir[TGC_PATH_MAX], g_status[TGC_PATH_MAX], g_cmd[TGC_PATH_MAX];

static const char *kv_find(const char *text, const char *key)
{
    const size_t n = strlen(key);
    for (const char *p = text; p && *p;) {
        const char *eol = strchr(p, '\n');
        const size_t len = eol ? (size_t)(eol - p) : strlen(p);
        if (len > n && !memcmp(p, key, n) && p[n] == '=') return p + n + 1;
        p = eol ? eol + 1 : NULL;
    }
    return NULL;
}

static int kv_int(const char *text, const char *key, int dflt)
{
    const char *v = kv_find(text, key);
    return v ? atoi(v) : dflt;
}

static void load_status(state_t *s)
{
    char t[512];
    s->has_status = tgc_read(g_status, t, sizeof t) >= 0 && !strncmp(t, "state=viewing", 13);
    if (!s->has_status) {
        memset(s, 0, sizeof *s);
        return;
    }
    s->link = kv_int(t, "link", 0);
    s->video = kv_int(t, "video", 0);
    s->dvr_cap = kv_int(t, "dvr_cap", 0);
    s->dvr_secs = kv_int(t, "dvr_secs", 0);
    s->dvr_replay = kv_int(t, "dvr_replay", 0);
    s->dvr_paused = kv_int(t, "dvr_paused", 0);
    s->dvr_pos = kv_int(t, "dvr_pos", 0);
    s->dvr_len = kv_int(t, "dvr_len", 0);
}

static int send_cmd(const char *line)
{
    return cmd_append(g_cmd, line);
}

/* Updates dvr_recovery=<val> in config/analog.conf atomically under config/.lock. */
static int save_dvr_recovery(int secs)
{
    char val[16];
    if (secs > 0) snprintf(val, sizeof val, "%d s", secs);
    else snprintf(val, sizeof val, "Off");
    const char *key = "dvr_recovery", *value = val;
    return tgc_cfg_set("analog", 1, &key, &value, NULL, NULL, 0);
}

/* ---- Mode 1: Explanatory card when DVR recovery is Off or empty -------------- */

static void draw_off_card(tg_ui *ui, int focus, int cap_secs, const char *err)
{
    uint32_t *px = tg_ui_pixels(ui);
    for (int y = CARD_Y; y < CARD_Y + CARD_H; y++)
        memset(px + (size_t)y * TG_UI_W + CARD_X, 0, (size_t)CARD_W * 4);
    tg_ui_rect(ui, CARD_X, CARD_Y, CARD_W, CARD_H, 28, C_BAR);
    tg_ui_outline(ui, CARD_X, CARD_Y, CARD_W, CARD_H, 28, 2, C_BAR_EDGE);

    const int x0 = CARD_X + 42;
    if (cap_secs <= 0) {
        tg_ui_text(ui, TG_FONT_TITLE, x0, CARD_Y + 34, "Signal-Loss Recovery DVR is Off", C_VALUE);
        tg_ui_text(ui, TG_FONT_BODY, x0, CARD_Y + 104,
                   "This is a crash-recovery loop, not full-flight SD card DVR.", C_PENDING);
        tg_ui_text(ui, TG_FONT_BODY, x0, CARD_Y + 148,
                   "It continuously buffers only the last 5, 10 or 15 seconds in RAM and", C_CAPTION);
        tg_ui_text(ui, TG_FONT_BODY, x0, CARD_Y + 186,
                   "freezes on signal loss so static never overwrites your crash footage.", C_CAPTION);
        if (err) tg_ui_text(ui, TG_FONT_SMALL, x0, CARD_Y + 228, err, C_PENDING);

        const int bw = 250, bh = 112, bgap = 22;
        const int bx0 = CARD_X + (CARD_W - (4 * bw + 3 * bgap)) / 2;
        const int by = CARD_Y + CARD_H - bh - 34;
        const char *caps[4] = { "ENABLE", "ENABLE", "ENABLE", "KEEP" };
        const char *vals[4] = { "5 s", "10 s", "15 s", "Off" };
        const int vh = tg_ui_line_height(ui, TG_FONT_TITLE);
        for (int i = 0; i < 4; i++) {
            const int bx = bx0 + i * (bw + bgap);
            tg_ui_rect(ui, bx, by, bw, bh, 18, focus == i ? C_TILE_ON : C_TILE);
            if (focus == i) tg_ui_outline(ui, bx, by, bw, bh, 18, 3, C_FOCUS);
            const int cw = tg_ui_text_width(ui, TG_FONT_SMALL, caps[i]);
            tg_ui_text(ui, TG_FONT_SMALL, bx + (bw - cw) / 2, by + 14, caps[i], C_CAPTION);
            const int vw = tg_ui_text_width(ui, TG_FONT_TITLE, vals[i]);
            tg_ui_text(ui, TG_FONT_TITLE, bx + (bw - vw) / 2, by + 18 + (bh - 18 - vh) / 2 + 4, vals[i], i < 3 ? C_GOOD : C_VALUE);
        }
    } else {
        char title[64];
        snprintf(title, sizeof title, "Recovery DVR Ready (%d s)", cap_secs);
        tg_ui_text(ui, TG_FONT_TITLE, x0, CARD_Y + 48, title, C_GOOD);
        tg_ui_text(ui, TG_FONT_BODY, x0, CARD_Y + 124,
                   "No video has been buffered yet.", C_VALUE);
        tg_ui_text(ui, TG_FONT_BODY, x0, CARD_Y + 168,
                   "Power on your VTX so the last seconds can be buffered in RAM.", C_CAPTION);
        const int bw = 260, bh = 84;
        const int bx = CARD_X + (CARD_W - bw) / 2;
        const int by = CARD_Y + CARD_H - bh - 38;
        tg_ui_rect(ui, bx, by, bw, bh, 18, C_TILE_ON);
        tg_ui_outline(ui, bx, by, bw, bh, 18, 3, C_FOCUS);
        const int vw = tg_ui_text_width(ui, TG_FONT_TITLE, "Close");
        tg_ui_text(ui, TG_FONT_TITLE, bx + (bw - vw) / 2, by + 22, "Close", C_VALUE);
    }
    tg_ui_present(ui);
}

static int run_off_card(int cap_secs)
{
    tg_ui *ui = tg_ui_open_popup_at("analog", CARD_X, CARD_Y, CARD_W, CARD_H);
    if (!ui) return 1;
    tg_ui_key_sounds(ui);
    int focus = cap_secs <= 0 ? 1 : 0; /* default highlight 10 s when Off */
    const char *err = NULL;
    draw_off_card(ui, focus, cap_secs, err);
    for (;;) {
        const int k = tg_ui_key(ui, POLL_MS);
        if (k == TG_UI_EXIT || k == TG_UI_BACK) break;
        if (cap_secs > 0) {
            if (k == TG_UI_OK) break;
            continue;
        }
        if (k != TG_UI_NONE) err = NULL;
        if (k == TG_UI_LEFT && focus > 0) focus--;
        else if (k == TG_UI_RIGHT && focus < 3) focus++;
        else if (k == TG_UI_OK) {
            if (focus < 3) {
                if (save_dvr_recovery(WIN_SECS[focus]) != 0)
                    err = "Could not save setting. Retry or choose Off.";
                else
                    break;
            } else {
                break;
            }
        }
        if (k != TG_UI_NONE) draw_off_card(ui, focus, cap_secs, err);
    }
    tg_ui_close(ui);
    return 0;
}

/* ---- Mode 2 & 3: Picker bar & Replay scrub bar ------------------------------ */

static int tile_x(int i) { return BAR_X + PAD + i * (TILE_W + GAP) + (i >= T_INFO ? SEP : 0); }

static void draw_tile(tg_ui *ui, int i, int focused, const char *caption, const char *value,
                      uint32_t value_color)
{
    const int x = tile_x(i), y = BAR_Y + PAD;
    tg_ui_rect(ui, x, y, TILE_W, TILE_H, 18, focused ? C_TILE_ON : C_TILE);
    if (focused) tg_ui_outline(ui, x, y, TILE_W, TILE_H, 18, 3, C_FOCUS);
    const int cw = tg_ui_text_width(ui, TG_FONT_SMALL, caption);
    tg_ui_text(ui, TG_FONT_SMALL, x + (TILE_W - cw) / 2, y + 14, caption, C_CAPTION);
    const int vw = tg_ui_text_width(ui, TG_FONT_TITLE, value);
    const int vh = tg_ui_line_height(ui, TG_FONT_TITLE);
    const int vx = x + (TILE_W - vw) / 2;
    const int vy = y + 16 + (TILE_H - 16 - vh) / 2 + VALUE_DROP;
    tg_ui_text(ui, TG_FONT_TITLE, vx, vy, value, value_color);
}

static void draw_picker(tg_ui *ui, const state_t *s, int focus, int manual)
{
    uint32_t *px = tg_ui_pixels(ui);
    for (int y = BAR_Y; y < BAR_Y + BAR_H; y++) memset(px + (size_t)y * TG_UI_W + BAR_X, 0, (size_t)BAR_W * 4);
    tg_ui_rect(ui, BAR_X, BAR_Y, BAR_W, BAR_H, 28, C_BAR);
    tg_ui_outline(ui, BAR_X, BAR_Y, BAR_W, BAR_H, 28, 1, C_BAR_EDGE);
    const int sep = tile_x(T_INFO) - SEP / 2 - GAP / 2;
    tg_ui_rect(ui, sep - 1, BAR_Y + PAD + 18, 2, TILE_H - 36, 1, C_BAR_EDGE);

    for (int i = 0; i < 3; i++) {
        char val[16];
        snprintf(val, sizeof val, "%d s", WIN_SECS[i]);
        const int avail = s->dvr_cap >= WIN_SECS[i] && s->dvr_secs > 0;
        draw_tile(ui, i, focus == i, "REPLAY", val, avail ? C_VALUE : C_DIM);
    }
    draw_tile(ui, T_ACTION, focus == T_ACTION, "CANCEL", "Skip", C_VALUE);
    char val[16];
    snprintf(val, sizeof val, "%d s", s->dvr_secs);
    draw_tile(ui, T_INFO, 0, manual ? "RECOVERY DVR" : "SIGNAL LOST", val, manual ? C_GOOD : C_PENDING);
    tg_ui_present(ui);
}

static void draw_scrub(tg_ui *ui, int active_secs, int paused, int pos, int len)
{
    uint32_t *px = tg_ui_pixels(ui);
    for (int y = BAR_Y; y < BAR_Y + BAR_H; y++) memset(px + (size_t)y * TG_UI_W + BAR_X, 0, (size_t)BAR_W * 4);
    tg_ui_rect(ui, BAR_X, BAR_Y, BAR_W, BAR_H, 28, C_BAR);
    tg_ui_outline(ui, BAR_X, BAR_Y, BAR_W, BAR_H, 28, 1, C_BAR_EDGE);

    const int x0 = BAR_X + 34, x1 = BAR_X + BAR_W - 34;
    const int tw = x1 - x0;
    const int safe_len = len > 0 ? len : active_secs * TG_DVR_FPS;
    const int safe_pos = pos < 0 ? 0 : pos >= safe_len ? safe_len - 1 : pos;

    /* Top row: status badge on left, timecode + frame counter on right */
    const char *badge = paused ? "PAUSED" : "REPLAY";
    const uint32_t bcol = paused ? C_PENDING : C_GOOD;
    tg_ui_rect(ui, x0, BAR_Y + 20, 118, 34, 10, C_TILE_ON);
    const int bw = tg_ui_text_width(ui, TG_FONT_SMALL, badge);
    tg_ui_text(ui, TG_FONT_SMALL, x0 + (118 - bw) / 2, BAR_Y + 25, badge, bcol);

    char win[32];
    snprintf(win, sizeof win, "Last %d s", active_secs);
    tg_ui_text(ui, TG_FONT_BODY, x0 + 136, BAR_Y + 22, win, C_VALUE);

    char tc[64];
    snprintf(tc, sizeof tc, "%.1f s / %.1f s   ·   Frame %d / %d",
             (double)safe_pos / TG_DVR_FPS, (double)safe_len / TG_DVR_FPS, safe_pos + 1, safe_len);
    const int tcw = tg_ui_text_width(ui, TG_FONT_BODY, tc);
    tg_ui_text(ui, TG_FONT_BODY, x1 - tcw, BAR_Y + 22, tc, C_VALUE);

    /* Middle: timeline progress bar with playhead */
    const int ty = BAR_Y + 80, th = 14;
    tg_ui_rect(ui, x0, ty, tw, th, 7, C_TRACK);
    const int fill = safe_len > 1 ? (int)((int64_t)safe_pos * tw / (safe_len - 1)) : tw;
    if (fill > 0) tg_ui_rect(ui, x0, ty, fill < 14 ? 14 : fill, th, 7, bcol);
    const int kx = x0 + fill - 10;
    tg_ui_rect(ui, kx < x0 ? x0 : kx > x1 - 20 ? x1 - 20 : kx, ty - 7, 20, th + 14, 10, C_FOCUS);

    /* Bottom: direct 5-way joystick legend (ASCII only — .tgf atlas has no ± glyph) */
    const char *hint = "LEFT / RIGHT  -1/+1 frame     UP / DOWN  +1/-1 s     OK  Play / Pause     BACK  Live";
    const int hw = tg_ui_text_width(ui, TG_FONT_SMALL, hint);
    tg_ui_text(ui, TG_FONT_SMALL, BAR_X + (BAR_W - hw) / 2, BAR_Y + BAR_H - 38, hint, C_CAPTION);
    tg_ui_present(ui);
}

static int default_focus(const state_t *s)
{
    if (s->dvr_cap >= 15) return T_15S;
    if (s->dvr_cap >= 10) return T_10S;
    return T_5S;
}

int main(int argc, char **argv)
{
    const int manual = argc > 1 && !strcmp(argv[1], "--manual");
    tgc_path(g_dir, sizeof g_dir, TG_PATH_ANALOG_DIR);
    tgc_join(g_status, sizeof g_status, g_dir, "analog.status");
    tgc_join(g_cmd, sizeof g_cmd, g_dir, TG_DVR_CMD_FILE);

    state_t s = { 0 };
    load_status(&s);
    if (!s.has_status) return 0;
    if (s.dvr_cap <= 0 || s.dvr_secs <= 0) {
        if (!manual) return 0;
        return run_off_card(s.dvr_cap);
    }

    tg_ui *ui = tg_ui_open_popup_at("analog", BAR_X, BAR_Y, BAR_W, BAR_H);
    if (!ui) {
        if (!manual) {
            for (int tries = 0; tries < 5 && send_cmd("retry") != 0; tries++) usleep(20000);
        }
        return 1;
    }
    tg_ui_key_sounds(ui);

    int focus = default_focus(&s);
    int replaying = 0, active_secs = 0, paused = 0, pos = 0, len = 0;
    int64_t last_key = tgc_mono_ms();
    draw_picker(ui, &s, focus, manual);

    for (;;) {
        const int k = tg_ui_key(ui, POLL_MS);
        const int64_t now = tgc_mono_ms();
        if (k == TG_UI_EXIT || k == TG_UI_BACK) break;
        if (k != TG_UI_NONE) last_key = now;

        int close_after = 0;
        if (!replaying) {
            switch (k) {
            case TG_UI_LEFT:
                if (focus > T_5S) focus--;
                break;
            case TG_UI_RIGHT:
                if (focus < T_ACTION) focus++;
                break;
            case TG_UI_OK:
                if (focus >= T_5S && focus <= T_15S) {
                    const int w = WIN_SECS[focus];
                    if (s.dvr_cap >= w && s.dvr_secs > 0) {
                        char line[32];
                        snprintf(line, sizeof line, "replay %d", w);
                        send_cmd(line);
                        replaying = 1;
                        active_secs = w;
                        paused = 0;
                        pos = 0;
                        len = (s.dvr_secs < w ? s.dvr_secs : w) * TG_DVR_FPS;
                    }
                } else if (focus == T_ACTION) {
                    close_after = 1;
                }
                break;
            }
        } else {
            int delta = 0;
            if (k == TG_UI_LEFT) delta = -1;
            else if (k == TG_UI_RIGHT) delta = 1;
            else if (k == TG_UI_UP) delta = TG_DVR_FPS;
            else if (k == TG_UI_DOWN) delta = -TG_DVR_FPS;
            else if (k == TG_UI_OK) {
                send_cmd("pause");
                paused = !paused;
            }
            if (delta != 0) {
                char line[32];
                snprintf(line, sizeof line, "step %d", delta);
                send_cmd(line);
                if (delta == 1 || delta == -1) paused = 1;
                pos += delta;
                if (pos < 0) pos = 0;
                if (len > 0 && pos >= len) pos = len - 1;
            }
        }
        if (close_after) break;

        load_status(&s);
        if (!s.has_status) break;
        if (!replaying && !manual && s.link && s.video) break;
        if (!replaying && now - last_key > TG_DVR_PROMPT_IDLE_MS) break;
        if (replaying) {
            if (s.dvr_replay > 0 && s.dvr_len > 0 && k == TG_UI_NONE) {
                pos = s.dvr_pos;
                len = s.dvr_len;
                paused = s.dvr_paused;
            }
            draw_scrub(ui, active_secs, paused, pos, len);
        } else {
            draw_picker(ui, &s, focus, manual);
        }
    }

    if (replaying) send_cmd("stop");
    tg_ui_close(ui);
    return 0;
}
