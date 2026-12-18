/*
 * SPDX-FileCopyrightText: 2026 Evgenij Spitsyn and ESP-KVM contributors
 * SPDX-License-Identifier: Apache-2.0
 *
 * ST7735S 128x160 colour LCD over SPI - the common 1.8" module, here as sold
 * with an EC11 encoder and a push button on the same board. It shares the SPI
 * pins and settings of the GC9A01 (disp_sclk, disp_mosi, ...), but not its
 * layout: that one is drawn for a 240 px round face, and this glass is a small
 * rectangle, upright or on its side. So the layout here is its own, a title bar
 * over a few lines of text, and the round panel's driver stays untouched.
 *
 * The controller is driven by hand over esp_lcd's SPI panel IO rather than
 * through a vendor panel component. There is no ST7735 driver in esp_lcd, and
 * the ST7789 one sends commands this controller does not have; its own init
 * is a dozen commands, and the window and the pixel write are two more.
 *
 * Tried on one module so far: a 1.8" ST7735S with an EC11 and a START key on
 * a 12-pin header, on a Waveshare ESP32-P4-NANO. Its colours are RGB, despite
 * the common advice that 1.8" boards are BGR, and its glass starts at 0,0 in
 * the RAM. Other batches may differ in both ("green tab" ones start at 2,1);
 * PANEL_BGR and PANEL_COL_OFS / PANEL_ROW_OFS are the knobs.
 */
#include "sdkconfig.h"

#if CONFIG_KVM_ENABLE_DISPLAY

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_log.h"
#include "esp_private/esp_cache_private.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "font5x7.h"
#include "icons.h"
#include "kvm_display_driver.h"
#include "kvm_settings.h"
#include "logo.h"
#include "qrcode.h"

#define TAG "st7735"

/* The glass as the controller sees it, upright. Turned a quarter, the two
   swap: everything below draws to s->w x s->h. */
#define NATIVE_W 128
#define NATIVE_H 160
#define FB_PIXELS (NATIVE_W * NATIVE_H)

/* Colour order and RAM offset of the module this was lit on; see the header.
   Red and blue came out swapped with BGR. */
#define PANEL_BGR 0
#define PANEL_COL_OFS 0
#define PANEL_ROW_OFS 0

/* The datasheet's slowest write cycle is 66 ns, so 15 MHz is in spec. These
   modules routinely take more, but on Dupont wires in spec is the place to
   start, and a frame of 40 KB still goes out in about 20 ms. */
#define PCLK_HZ (15 * 1000 * 1000)

/* network, video, health, the picture and media, as KVM_DISP_PAGE_* */
#define PAGE_COUNT 5
#define PICTURE_MS 200
#define PICTURE_WATCHED_MS 500
#define SPLASH_TICKS 3
#define FLUSH_BAND_ROWS 32

#define BAR_H 16 /* the title bar */

/* ST7735 commands, by their datasheet names. */
#define CMD_SWRESET 0x01
#define CMD_SLPIN 0x10
#define CMD_SLPOUT 0x11
#define CMD_NORON 0x13
#define CMD_INVOFF 0x20
#define CMD_DISPOFF 0x28
#define CMD_DISPON 0x29
#define CMD_CASET 0x2A
#define CMD_RASET 0x2B
#define CMD_RAMWR 0x2C
#define CMD_MADCTL 0x36
#define CMD_COLMOD 0x3A
#define CMD_FRMCTR1 0xB1
#define CMD_FRMCTR2 0xB2
#define CMD_FRMCTR3 0xB3
#define CMD_INVCTR 0xB4
#define CMD_PWCTR1 0xC0
#define CMD_PWCTR2 0xC1
#define CMD_PWCTR3 0xC2
#define CMD_PWCTR4 0xC3
#define CMD_PWCTR5 0xC4
#define CMD_VMCTR1 0xC5
#define CMD_GMCTRP1 0xE0
#define CMD_GMCTRN1 0xE1

#define MADCTL_MY 0x80
#define MADCTL_MX 0x40
#define MADCTL_MV 0x20
#define MADCTL_BGR 0x08

typedef struct {
    esp_lcd_panel_io_handle_t io;
    uint16_t *fb; /* RGB565, high byte first as the panel takes it, in PSRAM */
    uint16_t *pic; /* the picture page's copy of the screen, made on first use */
    int w, h;      /* the glass as drawn, after the turn */
    int col_ofs, row_ofs;
    int rst, bl;
    int bright;   /* backlight percent last set, 0 before the first */
    bool bl_pwm;  /* the backlight runs on LEDC, not a plain GPIO */
    uint32_t presses;
    bool primed;
    uint8_t screen;
    uint8_t splash;
    uint8_t viewers;
    int64_t page_us;
} st7735_ctx_t;

/* --- drawing ---------------------------------------------------------------- */

static inline uint16_t rgb(uint8_t r, uint8_t g, uint8_t b)
{
    const uint16_t v = (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
    return (uint16_t)((v >> 8) | (v << 8));
}

#define C_BG rgb(8, 10, 14)
#define C_BAR rgb(24, 30, 40)
#define C_WHITE rgb(235, 238, 245)
#define C_GREY rgb(140, 150, 165)
#define C_DIM rgb(38, 44, 54)
#define C_CYAN rgb(90, 200, 235)
#define C_GREEN rgb(90, 210, 120)
#define C_AMBER rgb(235, 190, 70)
#define C_RED rgb(235, 100, 90)

static void fill_rect(st7735_ctx_t *s, int x, int y, int w, int h, uint16_t c)
{
    if (x < 0) {
        w += x;
        x = 0;
    }
    if (y < 0) {
        h += y;
        y = 0;
    }
    if (x + w > s->w) {
        w = s->w - x;
    }
    if (y + h > s->h) {
        h = s->h - y;
    }
    for (int j = 0; j < h; j++) {
        uint16_t *row = s->fb + (size_t)(y + j) * s->w + x;
        for (int i = 0; i < w; i++) {
            row[i] = c;
        }
    }
}

static void fill(st7735_ctx_t *s, uint16_t c)
{
    fill_rect(s, 0, 0, s->w, s->h, c);
}

static void draw_char(st7735_ctx_t *s, int x, int y, char ch, int sc, uint16_t c)
{
    const uint8_t *g = font5x7[(ch < 0x20 || ch > 0x7F) ? 0 : (ch - 0x20)];
    for (int col = 0; col < 5; col++) {
        for (int row = 0; row < 7; row++) {
            if (g[col] & (1 << row)) {
                fill_rect(s, x + col * sc, y + row * sc, sc, sc, c);
            }
        }
    }
}

static int text_w(const char *str, int sc)
{
    const int n = (int)strlen(str);
    return n ? n * 6 * sc - sc : 0; /* no gap after the last glyph */
}

static void text_at(st7735_ctx_t *s, int x, int y, const char *str, int sc, uint16_t c)
{
    for (const char *p = str; *p; p++, x += 6 * sc) {
        draw_char(s, x, y, *p, sc, c);
    }
}

/* The largest scale up to @p max_sc at which @p str fits across the glass
   with a margin, down to 1; a string too long even then is cut by the edge,
   which on a status line is the end of a host name - the part that matters
   least. */
static int fit_scale(const st7735_ctx_t *s, const char *str, int max_sc)
{
    int sc = max_sc;
    while (sc > 1 && text_w(str, sc) > s->w - 4) {
        sc--;
    }
    return sc;
}

static void text_centered(st7735_ctx_t *s, int y, const char *str, int sc, uint16_t c)
{
    int x = (s->w - text_w(str, sc)) / 2;
    if (x < 2) {
        x = 2;
    }
    text_at(s, x, y, str, sc, c);
}

static void text_fit(st7735_ctx_t *s, int y, const char *str, int max_sc, uint16_t c)
{
    text_centered(s, y, str, fit_scale(s, str, max_sc), c);
}

static void bar(st7735_ctx_t *s, int x, int y, int w, int h, float frac, uint16_t fg)
{
    fill_rect(s, x, y, w, h, C_DIM);
    if (frac < 0) {
        frac = 0;
    } else if (frac > 1) {
        frac = 1;
    }
    fill_rect(s, x, y, (int)(w * frac + 0.5f), h, fg);
}

/* A label on the left and its value on the right, one line at scale 1. */
static void row_kv(st7735_ctx_t *s, int y, const char *label, const char *value, uint16_t vc)
{
    text_at(s, 4, y, label, 1, C_GREY);
    int x = s->w - 4 - text_w(value, 1);
    const int min_x = 4 + text_w(label, 1) + 6;
    if (x < min_x) {
        x = min_x; /* too long: it runs off the right edge rather than over the label */
    }
    text_at(s, x, y, value, 1, vc);
}

/* An 8x8 mark from icons.h, column-major, bit 0 at the top. */
static void draw_icon(st7735_ctx_t *s, int x, int y, const uint8_t g[8], uint16_t c)
{
    for (int col = 0; col < 8; col++) {
        for (int row = 0; row < 8; row++) {
            if (g[col] & (1u << row)) {
                fill_rect(s, x + col, y + row, 1, 1, c);
            }
        }
    }
}

/* The title bar: the page's mark and name, and a dot saying how the box is
   doing - green with a picture, amber linked but without one, red with no
   network. */
static void title(st7735_ctx_t *s, const kvm_display_status_t *st, const uint8_t icon[8], const char *name)
{
    fill_rect(s, 0, 0, s->w, BAR_H, C_BAR);
    draw_icon(s, 4, 4, icon, C_CYAN);
    text_at(s, 16, 4, name, 1, C_CYAN);
    const uint16_t dot = st->ip[0] ? (st->video_signal ? C_GREEN : C_AMBER) : C_RED;
    fill_rect(s, s->w - 12, 4, 8, 8, dot);
}

static void render_logo(st7735_ctx_t *s, const char *version)
{
    fill(s, C_BG);
    const int sc = (s->w - 16) / LOGO_COLS; /* 6 upright, 8 on its side */
    const int lw = LOGO_COLS * sc, lh = LOGO_ROWS * sc;
    const int x0 = (s->w - lw) / 2, y0 = (s->h - lh) / 2 - 8;
    for (int row = 0; row < LOGO_ROWS; row++) {
        for (int col = 0; col < LOGO_COLS; col++) {
            if (logo_px(col, row)) {
                fill_rect(s, x0 + col * sc, y0 + row * sc, sc, sc, C_WHITE);
            }
        }
    }
    if (version && version[0]) {
        text_centered(s, y0 + lh + 10, version, 1, C_GREY);
    }
}

/* --- the hotspot join code ------------------------------------------------- */

/* Whole pixels per module, or the module edges blur and the code stops
   scanning; the four-module quiet zone is part of the symbol. */
#define QR_QUIET 4

typedef struct {
    st7735_ctx_t *s;
    int top;
    int side; /* pixels drawn, 0 if it did not fit */
} qr_paint_t;

static void qr_paint(esp_qrcode_handle_t qr, void *user_data)
{
    qr_paint_t *p = user_data;
    st7735_ctx_t *s = p->s;
    const int modules = esp_qrcode_get_size(qr);
    const int total = modules + 2 * QR_QUIET;
    const int box = s->w < s->h - p->top - 24 ? s->w : s->h - p->top - 24;
    const int sc = box / total;
    if (sc < 1) {
        return;
    }
    const int side = total * sc;
    const int x0 = (s->w - side) / 2;
    fill_rect(s, x0, p->top, side, side, rgb(200, 205, 212));
    const uint16_t dark = rgb(10, 12, 16);
    for (int y = 0; y < modules; y++) {
        for (int x = 0; x < modules; x++) {
            if (esp_qrcode_get_module(qr, x, y)) {
                fill_rect(s, x0 + (QR_QUIET + x) * sc, p->top + (QR_QUIET + y) * sc, sc, sc, dark);
            }
        }
    }
    p->side = side;
}

static int draw_join_qr(st7735_ctx_t *s, int top, const char *payload)
{
    qr_paint_t paint = {.s = s, .top = top};
    esp_qrcode_config_t cfg = ESP_QRCODE_CONFIG_DEFAULT();
    cfg.display_func_with_cb = qr_paint;
    cfg.user_data = &paint;
    /* Version 4 is 33 modules, 41 with the quiet zone: three pixels each on
       128 px. Enough for an SSID and a passphrase of ordinary length; a longer
       one falls back to the text, which is better than a code too fine to scan. */
    cfg.max_qrcode_version = 4;
    cfg.qrcode_ecc_level = ESP_QRCODE_ECC_LOW;
    return esp_qrcode_generate(&cfg, payload) == ESP_OK ? paint.side : 0;
}

/* --- pages ------------------------------------------------------------------ */

static void uptime_text(char *out, size_t cap, uint32_t up)
{
    if (up < 3600) {
        snprintf(out, cap, "%um %us", (unsigned)(up / 60), (unsigned)(up % 60));
    } else if (up < 86400) {
        snprintf(out, cap, "%uh %um", (unsigned)(up / 3600), (unsigned)((up % 3600) / 60));
    } else {
        snprintf(out, cap, "%ud %uh", (unsigned)(up / 86400), (unsigned)((up % 86400) / 3600));
    }
}

static void page_network(st7735_ctx_t *s, const kvm_display_status_t *st)
{
    char buf[48];
    if (st->ap_mode && st->join_qr[0]) {
        fill(s, C_BG);
        title(s, st, icon_net, "HOTSPOT");
        const int side = draw_join_qr(s, BAR_H + 4, st->join_qr);
        if (side > 0) {
            /* Two lines fit under the code on 160 px, not three. A phone
               without a camera, or a laptop, needs the passphrase spelled
               out more than anyone needs telling what a QR code is for. */
            if (st->ap_pass[0]) {
                text_fit(s, BAR_H + 8 + side, st->ssid, 1, C_GREY);
                text_fit(s, BAR_H + 20 + side, st->ap_pass, 1, C_WHITE);
            } else {
                text_fit(s, BAR_H + 8 + side, "scan to join", 1, C_WHITE);
                text_fit(s, BAR_H + 20 + side, st->ssid, 1, C_GREY);
            }
            return;
        }
    }
    fill(s, C_BG);
    title(s, st, icon_net, st->ap_mode ? "AP RESCUE" : "NETWORK");
    int y = BAR_H + 10;
    text_fit(s, y, st->ip[0] ? st->ip : "no link", 2, st->ip[0] ? C_WHITE : C_RED);
    y += 26;
    if (st->ap_mode) {
        row_kv(s, y, "SSID", st->ssid, C_WHITE);
        y += 14;
        if (st->ap_pass[0]) {
            row_kv(s, y, "Pass", st->ap_pass, C_WHITE);
            y += 14;
        }
        return;
    }
    snprintf(buf, sizeof(buf), "%s.local", st->hostname);
    text_fit(s, y, buf, 1, C_GREY);
    y += 18;
    row_kv(s, y, "Link", st->link[0] ? st->link : "-", C_WHITE);
    y += 14;
    if (st->ssid[0]) {
        row_kv(s, y, "SSID", st->ssid, C_WHITE);
        y += 14;
    }
    if (st->ts_ip[0]) {
        row_kv(s, y, "TS", st->ts_ip, C_GREEN);
    }
}

static void page_video(st7735_ctx_t *s, const kvm_display_status_t *st)
{
    char buf[32];
    fill(s, C_BG);
    title(s, st, icon_video, "VIDEO");
    int y = BAR_H + 12;
    if (!st->video_signal) {
        text_fit(s, y + 10, "NO SIGNAL", 2, C_RED);
        y += 44;
    } else {
        snprintf(buf, sizeof(buf), "%ux%u", (unsigned)st->hres, (unsigned)st->vres);
        text_fit(s, y, buf, 2, C_WHITE);
        y += 26;
        snprintf(buf, sizeof(buf), "%u fps", (unsigned)st->fps);
        row_kv(s, y, "Rate", buf, C_WHITE);
        y += 14;
        row_kv(s, y, "Codec", st->codec, C_WHITE);
        y += 14;
    }
    snprintf(buf, sizeof(buf), "%u", (unsigned)(st->watch_browser + st->watch_webrtc + st->watch_vnc));
    row_kv(s, y, "Viewers", buf, C_WHITE);
    y += 14;
    const char *os = os_name(st->target_os);
    if (os) {
        row_kv(s, y, "Target", os, C_WHITE);
        y += 14;
    }
    static const char *const k_usb[] = {"no bus", "starting", "working", "asleep"};
    row_kv(s, y, "USB", k_usb[st->usb < 4 ? st->usb : 0], st->usb == 2 ? C_GREEN : C_AMBER);
}

static void page_health(st7735_ctx_t *s, const kvm_display_status_t *st)
{
    char buf[32];
    fill(s, C_BG);
    title(s, st, icon_health, "HEALTH");
    const int bw = s->w - 8;
    int y = BAR_H + 8;
    snprintf(buf, sizeof(buf), "%d C", st->temp_c);
    row_kv(s, y, "Temp", buf, C_WHITE);
    bar(s, 4, y + 10, bw, 5, st->temp_c / 90.0f,
        st->temp_c < 60 ? C_GREEN : st->temp_c < 75 ? C_AMBER : C_RED);
    y += 24;
    const float ram = st->heap_total_kb ? 1.0f - (float)st->heap_kb / (float)st->heap_total_kb : 0;
    snprintf(buf, sizeof(buf), "%u KB free", (unsigned)st->heap_kb);
    row_kv(s, y, "RAM", buf, C_WHITE);
    bar(s, 4, y + 10, bw, 5, ram, C_CYAN);
    y += 24;
    const float ps = st->psram_total_kb ? 1.0f - (float)st->psram_kb / (float)st->psram_total_kb : 0;
    snprintf(buf, sizeof(buf), "%u KB free", (unsigned)st->psram_kb);
    row_kv(s, y, "PSRAM", buf, C_WHITE);
    bar(s, 4, y + 10, bw, 5, ps, C_CYAN);
    y += 24;
    uptime_text(buf, sizeof(buf), st->uptime_s);
    row_kv(s, y, "Up", buf, C_WHITE);
    y += 14;
    row_kv(s, y, "FW", st->version, C_GREY);
}

static void page_media(st7735_ctx_t *s, const kvm_display_status_t *st)
{
    char buf[32];
    fill(s, C_BG);
    title(s, st, icon_media, "MEDIA");
    int y = BAR_H + 10;
    /* The name over as many lines as it takes, the whole of it: on a panel
       this size it is the one thing on the page worth the room. */
    const int per_line = (s->w - 8) / 6;
    const char *p = st->media;
    for (int line = 0; *p && line < 4; line++, y += 10) {
        char part[32];
        const int n = (int)strlen(p) < per_line ? (int)strlen(p) : per_line;
        snprintf(part, sizeof(part), "%.*s", n, p);
        text_at(s, 4, y, part, 1, C_WHITE);
        p += n;
    }
    y += 8;
    row_kv(s, y, "As", st->media_kind, C_WHITE);
    y += 14;
    row_kv(s, y, "From", st->media_src, C_WHITE);
    y += 14;
    media_size_text(buf, sizeof(buf), st->media_mb);
    row_kv(s, y, "Size", buf, C_WHITE);
    y += 14;
    row_kv(s, y, "Now", st->media_busy ? "reading" : "idle", st->media_busy ? C_GREEN : C_GREY);
}

/* The target's screen, as large as fits under the title bar. The picture
   comes from the core already scaled and in the panel's byte order, so it
   is a straight copy into the frame. */
static void page_picture(st7735_ctx_t *s, const kvm_display_status_t *st)
{
    const int box_w = s->w, box_h = s->h - BAR_H;
    int pw = 0, ph = 0;
    if (!s->pic) {
        s->pic = heap_caps_malloc((size_t)box_w * box_h * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    }
    if (!st->video_signal || !s->pic || kvm_display_picture(s->pic, box_w, box_h, &pw, &ph) != ESP_OK ||
        pw < 2 || ph < 2) {
        page_video(s, st); /* no picture: the video page says why */
        return;
    }
    char buf[24];
    fill(s, C_BG);
    snprintf(buf, sizeof(buf), "%ux%u", (unsigned)st->hres, (unsigned)st->vres);
    title(s, st, icon_video, buf);
    const int x0 = (box_w - pw) / 2, y0 = BAR_H + (box_h - ph) / 2;
    for (int y = 0; y < ph; y++) {
        memcpy(s->fb + (size_t)(y0 + y) * s->w + x0, s->pic + (size_t)y * pw, (size_t)pw * sizeof(uint16_t));
    }
}

static void render_notice(st7735_ctx_t *s, const kvm_display_status_t *st)
{
    fill(s, C_BG);
    /* A menu entry: its place in the list as a gauge along the top. */
    if (st->notice_pct >= 0) {
        bar(s, 0, 0, s->w, 6, st->notice_pct / 100.0f, C_CYAN);
    } else {
        fill_rect(s, 0, 0, s->w, 6, C_CYAN);
    }
    const kvm_disp_pic_t *pic = &st->notice_pic;
    const bool has_pic = KVM_DISP_ICON_KIND(pic->icon) != KVM_DISP_ICON_NONE;
    int y = s->h / 2 - 22;
    text_fit(s, y, st->notice, 2, C_WHITE);
    y += 24;
    text_fit(s, y, st->notice_detail, 1, C_GREY);
    if (has_pic) {
        /* The media list: the whole file name, which the title cuts at 15. */
        y += 16;
        text_fit(s, y, pic->label, 1, C_CYAN);
    }
}

static void render_page(st7735_ctx_t *s, const kvm_display_status_t *st)
{
    switch (s->screen) {
    case KVM_DISP_PAGE_NETWORK:
        page_network(s, st);
        break;
    case KVM_DISP_PAGE_VIDEO:
        page_video(s, st);
        break;
    case KVM_DISP_PAGE_HEALTH:
        page_health(s, st);
        break;
    case KVM_DISP_PAGE_PICTURE:
        page_picture(s, st);
        break;
    case KVM_DISP_PAGE_MEDIA:
        page_media(s, st);
        break;
    default:
        render_logo(s, NULL); /* no page ticked */
        break;
    }
}

/* --- the controller ---------------------------------------------------------- */

static esp_err_t cmd(st7735_ctx_t *s, int c, const uint8_t *p, size_t n)
{
    return esp_lcd_panel_io_tx_param(s->io, c, p, n);
}

/* The panel's own init, the one its maker ships for the ST7735S/R: frame rate,
   power and gamma. The controller comes out of reset with most of these, but
   not all modules come out of reset the same, and this is the sequence they
   are all tested with. */
static esp_err_t apply_turn(st7735_ctx_t *s, int quarter);

static esp_err_t panel_init(st7735_ctx_t *s, int quarter)
{
    if (s->rst >= 0) {
        gpio_set_direction(s->rst, GPIO_MODE_OUTPUT);
        gpio_set_level(s->rst, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(s->rst, 1);
    } else {
        cmd(s, CMD_SWRESET, NULL, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(150));
    esp_err_t err = cmd(s, CMD_SLPOUT, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(150)); /* 120 ms before the next command, says the datasheet */

    static const struct {
        uint8_t c, n;
        uint8_t d[16];
    } k_init[] = {
        {CMD_FRMCTR1, 3, {0x01, 0x2C, 0x2D}},
        {CMD_FRMCTR2, 3, {0x01, 0x2C, 0x2D}},
        {CMD_FRMCTR3, 6, {0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D}},
        {CMD_INVCTR, 1, {0x07}},
        {CMD_PWCTR1, 3, {0xA2, 0x02, 0x84}},
        {CMD_PWCTR2, 1, {0xC5}},
        {CMD_PWCTR3, 2, {0x0A, 0x00}},
        {CMD_PWCTR4, 2, {0x8A, 0x2A}},
        {CMD_PWCTR5, 2, {0x8A, 0xEE}},
        {CMD_VMCTR1, 1, {0x0E}},
        {CMD_INVOFF, 0, {0}},
        {CMD_COLMOD, 1, {0x05}}, /* 16 bits a pixel */
        {CMD_GMCTRP1, 16,
         {0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D, 0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10}},
        {CMD_GMCTRN1, 16,
         {0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D, 0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10}},
        {CMD_NORON, 0, {0}},
    };
    for (size_t i = 0; i < sizeof(k_init) / sizeof(k_init[0]); i++) {
        err = cmd(s, k_init[i].c, k_init[i].n ? k_init[i].d : NULL, k_init[i].n);
        if (err != ESP_OK) {
            return err;
        }
    }

    err = apply_turn(s, quarter);
    if (err != ESP_OK) {
        return err;
    }
    err = cmd(s, CMD_DISPON, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    return err;
}

/* Quarter turns clockwise, done by the controller. The RAM offset follows
   the axis it belongs to, so it swaps with them. */
static esp_err_t apply_turn(st7735_ctx_t *s, int quarter)
{
    static const uint8_t k_madctl[4] = {
        MADCTL_MX | MADCTL_MY, /* upright, connector at the bottom */
        MADCTL_MY | MADCTL_MV,
        0,
        MADCTL_MX | MADCTL_MV,
    };
    const uint8_t mad = (uint8_t)(k_madctl[quarter & 3] | (PANEL_BGR ? MADCTL_BGR : 0));
    const esp_err_t err = cmd(s, CMD_MADCTL, &mad, 1);
    if (err != ESP_OK) {
        return err;
    }
    if (quarter & 1) {
        s->w = NATIVE_H;
        s->h = NATIVE_W;
        s->col_ofs = PANEL_ROW_OFS;
        s->row_ofs = PANEL_COL_OFS;
    } else {
        s->w = NATIVE_W;
        s->h = NATIVE_H;
        s->col_ofs = PANEL_COL_OFS;
        s->row_ofs = PANEL_ROW_OFS;
    }
    return ESP_OK;
}

/*
 * The frame in bands rather than in one transfer, for the reason the round
 * panel's flush() gives at length: one transfer of the whole frame can have
 * the SPI driver ask for an internal copy of it, and internal memory is what
 * everything else on this chip is short of. Each band sets its window first;
 * tx_param waits for the colour write before it, so the order holds.
 */
static esp_err_t flush(st7735_ctx_t *s)
{
    for (int y = 0; y < s->h; y += FLUSH_BAND_ROWS) {
        const int rows = (y + FLUSH_BAND_ROWS <= s->h) ? FLUSH_BAND_ROWS : (s->h - y);
        const int x0 = s->col_ofs, x1 = s->col_ofs + s->w - 1;
        const int y0 = s->row_ofs + y, y1 = s->row_ofs + y + rows - 1;
        const uint8_t ca[4] = {(uint8_t)(x0 >> 8), (uint8_t)x0, (uint8_t)(x1 >> 8), (uint8_t)x1};
        const uint8_t ra[4] = {(uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1};
        esp_err_t err = cmd(s, CMD_CASET, ca, 4);
        if (err == ESP_OK) {
            err = cmd(s, CMD_RASET, ra, 4);
        }
        if (err == ESP_OK) {
            err = esp_lcd_panel_io_tx_color(s->io, CMD_RAMWR, s->fb + (size_t)y * s->w,
                                            (size_t)rows * s->w * sizeof(uint16_t));
        }
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

/* --- backlight --------------------------------------------------------------- */

/* LEDC timer 1, channel 1, as the round panel uses: only one panel is ever
   attached, and the pin probe in kvm_web keeps to timer 3 and channel 7. */
#define BL_TIMER LEDC_TIMER_1
#define BL_CHANNEL LEDC_CHANNEL_1
#define BL_BITS LEDC_TIMER_10_BIT

static void backlight_duty(st7735_ctx_t *s, int pct)
{
    if (s->bl_pwm) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, BL_CHANNEL, (uint32_t)(((1u << BL_BITS) - 1) * pct / 100));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, BL_CHANNEL);
    } else {
        gpio_set_level(s->bl, pct > 0);
    }
}

/* With BLK left open the module lights its own backlight (a pull-up on the
   transistor's base), so disp_bl at -1 is a working screen, just one that
   cannot dim. */
static void backlight_set(st7735_ctx_t *s, int pct)
{
    if (s->bl < 0 || pct == s->bright) {
        return;
    }
    if (pct < 5) {
        pct = 5;
    } else if (pct > 100) {
        pct = 100;
    }
    if (!s->bright) {
        const ledc_timer_config_t t = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = BL_BITS,
                                       .timer_num = BL_TIMER, .freq_hz = 20000, .clk_cfg = LEDC_AUTO_CLK};
        const ledc_channel_config_t c = {.gpio_num = s->bl, .speed_mode = LEDC_LOW_SPEED_MODE,
                                         .channel = BL_CHANNEL, .timer_sel = BL_TIMER, .duty = 0};
        if (ledc_timer_config(&t) != ESP_OK || ledc_channel_config(&c) != ESP_OK) {
            gpio_set_direction(s->bl, GPIO_MODE_OUTPUT);
            gpio_set_level(s->bl, 1);
            s->bright = 100;
            return;
        }
        s->bl_pwm = true;
    }
    backlight_duty(s, pct);
    s->bright = pct;
}

/* --- the driver -------------------------------------------------------------- */

static esp_err_t attach(void **ctx)
{
    const int sclk = (int)kvm_setting_int("disp_sclk");
    const int mosi = (int)kvm_setting_int("disp_mosi");
    const int cs = (int)kvm_setting_int("disp_cs");
    const int dc = (int)kvm_setting_int("disp_dc");
    if (sclk < 0 || mosi < 0 || cs < 0 || dc < 0) {
        ESP_LOGW(TAG, "the SPI LCD needs SCLK, MOSI, CS and DC pins set");
        return ESP_ERR_INVALID_ARG;
    }

    st7735_ctx_t *s = calloc(1, sizeof(*s));
    if (!s) {
        return ESP_ERR_NO_MEM;
    }
    s->rst = (int)kvm_setting_int("disp_rst");
    s->bl = (int)kvm_setting_int("disp_bl");
    s->splash = SPLASH_TICKS;
    s->w = NATIVE_W;
    s->h = NATIVE_H;

    /* Cache-aligned and DMA-capable, so the SPI driver sends straight from
       PSRAM instead of copying each band to internal memory. */
    size_t align = 64;
    (void)esp_cache_get_alignment(MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA, &align);
    if (align == 0) {
        align = 64;
    }
    const size_t fb_bytes = ((FB_PIXELS * sizeof(uint16_t)) + align - 1) / align * align;
    s->fb = heap_caps_aligned_alloc(align, fb_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_DMA);
    if (!s->fb) {
        free(s);
        return ESP_ERR_NO_MEM;
    }

    const spi_bus_config_t bus = {
        .sclk_io_num = sclk,
        .mosi_io_num = mosi,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = NATIVE_H * FLUSH_BAND_ROWS * sizeof(uint16_t),
    };
    esp_err_t err = spi_bus_initialize(CONFIG_KVM_GC9A01_SPI_HOST, &bus, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE /* already initialised */) {
        goto fail_fb;
    }
    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = dc,
        .cs_gpio_num = cs,
        .pclk_hz = PCLK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
        .flags.psram_dma_direct = 1,
    };
    err = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)CONFIG_KVM_GC9A01_SPI_HOST, &io_cfg, &s->io);
    if (err != ESP_OK) {
        goto fail_bus;
    }
    const int quarter = kvm_display_turn();
    err = panel_init(s, quarter);
    if (err != ESP_OK) {
        goto fail_io;
    }
    fill(s, C_BG);
    (void)flush(s); /* the RAM holds noise after power-up; clear it before the light */
    backlight_set(s, kvm_display_brightness());

    ESP_LOGI(TAG, "ST7735S %dx%d up on SPI%d (sclk %d mosi %d cs %d dc %d rst %d bl %d)", s->w, s->h,
             CONFIG_KVM_GC9A01_SPI_HOST, sclk, mosi, cs, dc, s->rst, s->bl);
    *ctx = s;
    return ESP_OK;

fail_io:
    esp_lcd_panel_io_del(s->io);
fail_bus:
    (void)spi_bus_free(CONFIG_KVM_GC9A01_SPI_HOST);
fail_fb:
    free(s->fb);
    free(s);
    return err == ESP_OK ? ESP_FAIL : err;
}

static uint32_t next_render_ms(void *ctx)
{
    const st7735_ctx_t *s = ctx;
    if (s->splash || s->screen != KVM_DISP_PAGE_PICTURE) {
        return 0;
    }
    return s->viewers ? PICTURE_WATCHED_MS : PICTURE_MS;
}

/* Paging follows the round panel's render(): the button moves on at once and
   restarts the dwell, the dwell is by the clock, and a notice outranks it all. */
static esp_err_t render(void *ctx, const kvm_display_status_t *status)
{
    st7735_ctx_t *s = ctx;
    const int64_t now = esp_timer_get_time();
    s->viewers = status->viewers;
    const uint8_t shown = kvm_disp_page_valid(status->pages, s->screen, PAGE_COUNT);
    if (shown != s->screen) {
        s->screen = shown;
        s->page_us = now;
    }
    backlight_set(s, kvm_display_brightness());
    if (status->notice[0]) {
        s->splash = 0;
        render_notice(s, status);
        return flush(s);
    }
    if (!s->primed) {
        s->primed = true;
        s->presses = status->page_presses;
    }
    if (status->page_presses != s->presses) {
        s->presses = status->page_presses;
        s->splash = 0;
        s->page_us = now;
        s->screen = kvm_disp_page_next(status->pages, s->screen, PAGE_COUNT);
        render_page(s, status);
        return flush(s);
    }
    if (s->splash > 0) {
        s->splash--;
        render_logo(s, status->version);
        return flush(s);
    }
    if (!s->page_us) {
        s->page_us = now;
    }
    render_page(s, status);
    const esp_err_t err = flush(s);
    if (status->dwell_s && now - s->page_us >= (int64_t)status->dwell_s * 1000000 - 500000) {
        s->page_us = now;
        s->screen = kvm_disp_page_next(status->pages, s->screen, PAGE_COUNT);
    }
    return err;
}

static void detach(void *ctx)
{
    st7735_ctx_t *s = ctx;
    if (!s) {
        return;
    }
    if (s->io) {
        /* Switching the display off in Settings, or by a button, ends here.
           With no backlight pin the light stays on, and DISPOFF over it is a
           white glass; leave the glass on and black instead, as panel_sleep()
           does. The controller keeps that frame once the bus is gone. */
        if (s->bl < 0) {
            fill(s, 0);
            (void)flush(s);
        } else {
            cmd(s, CMD_DISPOFF, NULL, 0);
        }
        esp_lcd_panel_io_del(s->io);
    }
    (void)spi_bus_free(CONFIG_KVM_GC9A01_SPI_HOST);
    if (s->bl >= 0) {
        if (s->bright) {
            ledc_stop(LEDC_LOW_SPEED_MODE, BL_CHANNEL, 0);
        }
        gpio_set_level(s->bl, 0);
    }
    heap_caps_free(s->pic);
    free(s->fb);
    free(s);
}

/* A new quarter is one MADCTL: the controller scans its RAM the other way
   round, and the render that follows fills it at the new size. No reset, so
   the glass does not blank as it would through detach() and attach(). */
static esp_err_t turn(void *ctx, int quarter)
{
    st7735_ctx_t *s = ctx;
    const esp_err_t err = apply_turn(s, quarter);
    /* The picture page's buffer is the shape of its box, which turns too:
       from on its side to upright it would be too small. */
    heap_caps_free(s->pic);
    s->pic = NULL;
    return err;
}

/* Dark is the backlight off and the controller asleep. Without a backlight
   pin the light cannot go off, and a glass switched off over a lit backlight
   shows white (these are normally-white panels), so then the glass stays on
   and only goes black. */
static void panel_sleep(void *ctx, bool asleep)
{
    st7735_ctx_t *s = ctx;
    if (!s) {
        return;
    }
    if (s->bl < 0 || !s->bright) {
        if (asleep) {
            fill(s, 0);
            (void)flush(s);
        }
        return; /* awake: the next render redraws the whole frame */
    }
    backlight_duty(s, asleep ? 0 : s->bright);
    if (asleep) {
        cmd(s, CMD_DISPOFF, NULL, 0);
        cmd(s, CMD_SLPIN, NULL, 0);
    } else {
        cmd(s, CMD_SLPOUT, NULL, 0);
        vTaskDelay(pdMS_TO_TICKS(120));
        cmd(s, CMD_DISPON, NULL, 0);
    }
}

const kvm_display_driver_t kvm_display_st7735 = {
    .name = "st7735",
    .label = "ST7735S 128x160",
    .attach = attach,
    .render = render,
    .detach = detach,
    .next_render_ms = next_render_ms,
    .sleep = panel_sleep,
    .turn = turn,
};

#endif /* CONFIG_KVM_ENABLE_DISPLAY */
