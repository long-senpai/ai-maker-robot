#pragma once
// Bao ve OLED I2C (0.91" SSD1306 phu, 1.3" SH1106 chinh) khoi day long / nhieu nguon dong co.
//
// Loi cu (khach bao 2026-12-06, ban 1.3.1-beta):
//  - io_config.transaction_timeout_ms = 0 -> IDF hieu la CHO VO HAN. Day SDA/SCL chap chon
//    hoac bus ket thi LVGL task dung han trong luc giu khoa LVGL -> ca robot dung (TFT dung mat,
//    chu "Dang kiem tra phien ban" dung mai, man phu treo chu).
//  - Loi I2C thi IDF khong goi on_color_trans_done -> LVGL khong bao gio nhan flush_ready -> treo.
//  - OLED tu reset khi sut ap (dong co, loa) -> man tat, khong ai khoi tao lai.
//
// Cach sua:
//  - timeout 50 ms cho moi giao dich (goi kTimeoutMs khi tao IO).
//  - boc draw_bitmap: loi -> tu bao flush_ready, danh dau "offline" va bo qua I2C cho den khi
//    OLED tra loi lai (khong lam cham LVGL khi rut OLED).
//  - lv_timer 1 s: offline -> reset bus, probe 0x3C, init lai, ve lai ca man.
//    SSD1306: moi 20 s gui lai lenh cau hinh (khong co lenh tat man nen khong nhap nhay) de
//    OLED vua tu reset vi sut ap tu sang lai.

#include <atomic>
#include <driver/i2c_master.h>
#include <esp_lcd_panel_interface.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_log.h>
#include <lvgl.h>

namespace oled_guard {

constexpr int kTimeoutMs = 50;

struct State {
    i2c_master_bus_handle_t bus = nullptr;
    esp_lcd_panel_io_handle_t io = nullptr;
    esp_lcd_panel_t* panel = nullptr;
    lv_display_t* disp = nullptr;
    esp_err_t (*orig_draw)(esp_lcd_panel_t*, int, int, int, int, const void*) = nullptr;
    bool mirror_x = false, mirror_y = false;
    bool mirror_set = false;   // SetMirror da goi (lat 180 do) truoc Install: giu gia tri do
    bool ssd1306 = false;
    int height = 32;
    std::atomic<bool> offline{false};
    std::atomic<uint32_t> errors{0};
    uint32_t recoveries = 0;
    uint32_t tick = 0;
};

inline State& S() {
    static State s;
    return s;
}

inline esp_err_t GuardedDraw(esp_lcd_panel_t* p, int x0, int y0, int x1, int y1, const void* data) {
    auto& s = S();
    if (s.offline.load()) {
        if (s.disp) lv_display_flush_ready(s.disp);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = s.orig_draw(p, x0, y0, x1, y1, data);
    if (err != ESP_OK) {
        // IDF khong goi on_color_trans_done khi loi: tu tra flush_ready, LVGL khong treo
        if (s.disp) lv_display_flush_ready(s.disp);
        s.errors++;
        if (!s.offline.exchange(true)) ESP_LOGW("OledGuard", "OLED I2C error %s - offline, will retry", esp_err_to_name(err));
    }
    return err;
}

// Lenh cau hinh SSD1306 khong co DISP_OFF: gui lai luc dang chay khong lam nhay man
inline esp_err_t SoftConfigSsd1306() {
    auto& s = S();
    esp_err_t e = ESP_OK;
    if (e == ESP_OK) e = esp_lcd_panel_io_tx_param(s.io, 0xA8, (uint8_t[]){uint8_t(s.height - 1)}, 1);  // multiplex
    if (e == ESP_OK) e = esp_lcd_panel_io_tx_param(s.io, 0xDA, (uint8_t[]){uint8_t(s.height == 64 ? 0x12 : 0x02)}, 1);
    if (e == ESP_OK) e = esp_lcd_panel_io_tx_param(s.io, 0x20, (uint8_t[]){0x00}, 1);  // horizontal addressing
    if (e == ESP_OK) e = esp_lcd_panel_io_tx_param(s.io, 0x8D, (uint8_t[]){0x14}, 1);  // charge pump on
    if (e == ESP_OK) e = esp_lcd_panel_mirror(s.panel, s.mirror_x, s.mirror_y);
    if (e == ESP_OK) e = esp_lcd_panel_disp_on_off(s.panel, true);
    return e;
}

inline void Redraw() {
    auto& s = S();
    if (s.disp) lv_obj_invalidate(lv_display_get_screen_active(s.disp));
}

// Chay trong LVGL task (lv_timer), da giu khoa LVGL nen khong chen vao giua mot lan flush
inline void TimerCb(lv_timer_t*) {
    auto& s = S();
    s.tick++;
    if (s.offline.load()) {
        if (s.tick % 2) return;  // thu lai moi 2 s
        i2c_master_bus_reset(s.bus);
        if (i2c_master_probe(s.bus, 0x3C, 20) != ESP_OK) return;
        esp_err_t e = esp_lcd_panel_init(s.panel);
        if (e == ESP_OK) e = esp_lcd_panel_mirror(s.panel, s.mirror_x, s.mirror_y);
        if (e == ESP_OK) e = esp_lcd_panel_disp_on_off(s.panel, true);
        if (e != ESP_OK) return;
        s.recoveries++;
        ESP_LOGW("OledGuard", "OLED back (recovery #%u, errors %u)", (unsigned)s.recoveries, (unsigned)s.errors.load());
        s.offline = false;
        Redraw();
        return;
    }
    if (s.ssd1306 && s.tick % 20 == 0) {
        if (SoftConfigSsd1306() != ESP_OK) {
            s.offline = true;  // GuardedDraw khong goi duoc luc nay; lan sau se khoi phuc
            return;
        }
        Redraw();  // OLED tu reset vi sut ap thi RAM man trong: ve lai
    }
}

// Goi ngay sau lvgl_port_add_disp, trong khi giu khoa LVGL.
inline void Install(i2c_master_bus_handle_t bus, esp_lcd_panel_io_handle_t io, esp_lcd_panel_handle_t panel,
                    lv_display_t* disp, bool mirror_x, bool mirror_y, bool ssd1306, int height) {
    auto& s = S();
    if (s.panel != nullptr || panel == nullptr || disp == nullptr) return;
    s.bus = bus;
    s.io = io;
    s.panel = panel;
    s.disp = disp;
    if (!s.mirror_set) {
        s.mirror_x = mirror_x;
        s.mirror_y = mirror_y;
    }
    s.ssd1306 = ssd1306;
    s.height = height;
    s.orig_draw = panel->draw_bitmap;
    panel->draw_bitmap = GuardedDraw;
    lv_timer_create(TimerCb, 1000, nullptr);
}

// Goi moi khi doi huong man (lat 180 do) de lan khoi phuc sau van dung huong
inline void SetMirror(bool mirror_x, bool mirror_y) {
    auto& s = S();
    s.mirror_x = mirror_x;
    s.mirror_y = mirror_y;
    s.mirror_set = true;
}

inline uint32_t Errors() { return S().errors.load(); }
inline uint32_t Recoveries() { return S().recoveries; }
inline bool Offline() { return S().offline.load(); }

}  // namespace oled_guard
