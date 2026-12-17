#pragma once
// Man phu OLED 0.91" (SSD1306 128x32, 0x3C) cho Robot V1, cam chung day I2C voi cam bien TOF
// (mac dinh SDA 1 / SCL 2, doi duoc tren trang Chan cam). Chi bat khi man chinh la man mau:
// man chinh OLED da dung oled_guard (mot ban duy nhat).
// Dong 1: trang thai (Dang nghe / Dang noi / gio khi cho). Dong 2: cau hoi thoai, chay chu.

#include <esp_log.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lvgl_port.h>
#include <esp_timer.h>
#include <driver/i2c_master.h>
#include <ctime>
#include <string>

#include "application.h"
#include "assets/lang_config.h"
#include "display/display.h"
#include "display/lvgl_display/lvgl_theme.h"
#include "../aimaker-s3cam-robot/oled_guard.h"

class SubOled {
public:
    static constexpr int kW = 128;
    static constexpr int kH = 32;

    // Goi sau khi man chinh (TFT) da tao xong (lvgl_port da chay). Khong co OLED thi bo qua.
    bool Attach(i2c_master_bus_handle_t bus, Display* main) {
        if (bus == nullptr || main == nullptr || disp_ != nullptr) return disp_ != nullptr;
        main_ = main;
        if (i2c_master_probe(bus, 0x3C, 50) != ESP_OK) {
            ESP_LOGI(kTag, "No 0.91\" OLED at 0x3C on the sensor I2C bus");
            return false;
        }
        esp_lcd_panel_io_i2c_config_t io_config = {};
        io_config.dev_addr = 0x3C;
        io_config.scl_speed_hz = 400 * 1000;
        io_config.transaction_timeout_ms = oled_guard::kTimeoutMs;  // 0 = cho vo han -> treo ca robot
        io_config.control_phase_bytes = 1;
        io_config.dc_bit_offset = 6;
        io_config.lcd_cmd_bits = 8;
        io_config.lcd_param_bits = 8;
        if (esp_lcd_new_panel_io_i2c(bus, &io_config, &io_) != ESP_OK) {
            ESP_LOGW(kTag, "OLED: panel IO failed");
            return false;
        }
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.reset_gpio_num = GPIO_NUM_NC;
        panel_config.bits_per_pixel = 1;
        esp_lcd_panel_ssd1306_config_t ssd1306_config = {.height = kH};
        panel_config.vendor_config = &ssd1306_config;
        if (esp_lcd_new_panel_ssd1306(io_, &panel_config, &panel_) != ESP_OK ||
            esp_lcd_panel_reset(panel_) != ESP_OK || esp_lcd_panel_init(panel_) != ESP_OK) {
            ESP_LOGW(kTag, "OLED: init failed");
            return false;
        }
        esp_lcd_panel_disp_on_off(panel_, true);

        lvgl_port_display_cfg_t cfg = {};
        cfg.io_handle = io_;
        cfg.panel_handle = panel_;
        cfg.buffer_size = kW * kH;
        cfg.hres = kW;
        cfg.vres = kH;
        cfg.monochrome = true;
        cfg.rotation.mirror_x = true;   // chu lon nguoc thi doi 2 dong nay thanh false
        cfg.rotation.mirror_y = true;
        cfg.flags.buff_dma = 1;

        DisplayLockGuard lock(main_);
        disp_ = lvgl_port_add_disp(&cfg);
        if (disp_ == nullptr) {
            ESP_LOGW(kTag, "OLED: lvgl_port_add_disp failed");
            return false;
        }
        oled_guard::Install(bus, io_, panel_, disp_, cfg.rotation.mirror_x, cfg.rotation.mirror_y, true, kH);

        lv_obj_t* scr = lv_display_get_screen_active(disp_);
        lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
        lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
        status_ = lv_label_create(scr);
        lv_obj_set_width(status_, kW);
        lv_obj_align(status_, LV_ALIGN_TOP_LEFT, 0, 0);
        lv_label_set_long_mode(status_, LV_LABEL_LONG_CLIP);
        text_ = lv_label_create(scr);
        lv_obj_set_width(text_, kW);
        lv_obj_align(text_, LV_ALIGN_TOP_LEFT, 0, kH / 2);
        lv_label_set_long_mode(text_, LV_LABEL_LONG_SCROLL_CIRCULAR);
        for (auto* l : {status_, text_}) {
            lv_obj_set_style_text_color(l, lv_color_white(), 0);
            lv_label_set_text(l, "");
        }
        ApplyFont();
        lv_timer_create(TimerCb, 500, this);   // chay trong task LVGL (da giu khoa)
        ESP_LOGI(kTag, "0.91\" OLED ready (secondary screen)");
        return true;
    }

    bool present() const { return disp_ != nullptr; }

    void Chat(const char* role, const char* content) {
        if (disp_ == nullptr || content == nullptr) return;
        DisplayLockGuard lock(main_);
        if (test_until_ != 0) return;
        ApplyFont();
        lv_label_set_text(text_, content);
    }

    // Tab Kiem tra: hien 2 dong trong 6 giay
    void Test(const char* line1, const char* line2) {
        if (disp_ == nullptr) return;
        DisplayLockGuard lock(main_);
        test_until_ = esp_timer_get_time() / 1000 + 6000;
        lv_label_set_text(status_, line1);
        lv_label_set_text(text_, line2);
    }

private:
    static constexpr const char* kTag = "SubOled";
    Display* main_ = nullptr;
    esp_lcd_panel_io_handle_t io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    lv_display_t* disp_ = nullptr;
    lv_obj_t* status_ = nullptr;
    lv_obj_t* text_ = nullptr;
    int64_t test_until_ = 0;
    std::string last_status_;

    void ApplyFont() {
        auto* theme = static_cast<LvglTheme*>(main_->GetTheme());
        if (theme == nullptr || theme->text_font() == nullptr) return;
        const lv_font_t* font = theme->text_font()->font();
        lv_obj_set_style_text_font(status_, font, 0);
        lv_obj_set_style_text_font(text_, font, 0);
    }

    static void TimerCb(lv_timer_t* t) {
        static_cast<SubOled*>(lv_timer_get_user_data(t))->Tick();
    }

    void Tick() {
        if (test_until_ != 0) {
            if (esp_timer_get_time() / 1000 < test_until_) return;
            test_until_ = 0;
            lv_label_set_text(text_, "");
            last_status_.clear();
        }
        std::string s;
        switch (Application::GetInstance().GetDeviceState()) {
            case kDeviceStateListening: s = Lang::Strings::LISTENING; break;
            case kDeviceStateSpeaking: s = Lang::Strings::SPEAKING; break;
            case kDeviceStateConnecting: s = Lang::Strings::CONNECTING; break;
            case kDeviceStateIdle: {
                time_t now = time(nullptr);
                struct tm tm;
                localtime_r(&now, &tm);
                if (tm.tm_year >= 2025 - 1900) {
                    char buf[8];
                    strftime(buf, sizeof(buf), "%H:%M", &tm);
                    s = buf;
                } else {
                    s = Lang::Strings::STANDBY;
                }
                break;
            }
            default: s = ""; break;
        }
        if (s != last_status_) {
            last_status_ = s;
            ApplyFont();
            lv_label_set_text(status_, s.c_str());
        }
    }
};
