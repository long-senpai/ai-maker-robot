#pragma once
// Tu kiem tra robot (tab "Kiem tra" tren trang robot). Dung chung cho Robot V1, kit AI S3 va Robot V2:
// board noi phan cung qua Hooks; hook nao de trong = robot khong co bo phan do (bo khoi danh sach).
//   Tu dong: {"cmd":"test_auto"} chay het cac muc trong task rieng (~10 giay), trang hoi lai bang test_get.
//   Tung bo phan: {"cmd":"test_part","part":"spk|mic|tof|oled|cam|lcd|touch|motor|led","act":"..."}
//   Nguoi dung xac nhan: {"cmd":"test_set","part":"lcd","r":"ok|bad"}
// Ket qua luu NVS "selftest"/"last" (dang "mem=ok;wifi=ok;tof=bad;...") va dua vao hop den (diag).
// Muc "man" = robot khong tu biet duoc (man hinh, cam ung, banh xe, den), can nguoi dung tu thu.

#include <cJSON.h>
#include <esp_flash.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <algorithm>
#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include "application.h"
#include "assets/lang_config.h"
#include "settings.h"

class RobotSelfTest {
public:
    struct MicStats { int peak = 0, spread = 0, frames = 0; };

    struct Hooks {
        // Man chinh: tieu de, noi dung, mau nen RGB565 (man mau), thoi gian ms, doi mau (thu man)
        std::function<void(const std::string&, const std::string&, uint16_t, int, bool)> show;
        std::function<void()> hide;
        bool color_screen = true;   // false: OLED trang den (thu man = doc chu)
        // OLED 0.91" phu (V2). has_oled de trong = khong co muc nay
        std::function<bool()> has_oled;
        std::function<void(const char*, const char*)> oled_text;
        std::function<bool()> camera_ok;   // chup thu 1 khung; de trong = robot khong co camera
        // Mic: thong ke tu lan goi truoc, muc 0..100
        std::function<MicStats()> mic_stats;
        std::function<int()> mic_level;
        std::string mic_fix;
        // Cam bien khoang cach (de trong = khong co)
        std::function<bool()> tof_redetect;   // true = dang co cam bien (thu nhan lai neu chua thay)
        std::function<bool()> tof_present;    // chi doc, khong thu nhan lai
        std::function<int()> tof_mm;
        std::function<int()> tof_reads;       // so lan do duoc tu khi bat may
        std::function<bool()> tof_stale;      // lau khong do duoc
        std::string tof_fix;
        // Banh xe (de trong = khong co)
        std::function<void(int wheel, int ms)> wheel_run;   // wheel 0 trai, 1 phai: quay tien
        std::function<void(int wheel)> wheel_invert;
        std::function<void()> wheel_swap;
        std::function<void(bool*, bool*, bool*)> wheel_cfg;   // inv_l, inv_r, swap
        std::function<void()> stop;
        // Den trang tri (de trong = khong co): nhay ms mili giay
        std::function<void(int ms)> led_blink;
        bool touch = true;
        std::string touch_where = "trên đầu robot";
    };

    void Init(Hooks h) {
        h_ = std::move(h);
        auto add = [this](const char* k, const char* n) { items_.push_back({k, n, "", "", ""}); };
        add("mem", "Bộ nhớ");
        add("wifi", "WiFi");
        if (h_.tof_redetect) add("tof", "Cảm biến khoảng cách");
        if (h_.has_oled) add("oled", "Màn phụ OLED");
        if (h_.mic_stats) add("mic", "Mic");
        add("spk", "Loa");
        if (h_.camera_ok) add("cam", "Camera");
        add("lcd", "Màn hình");
        if (h_.touch) add("touch", "Cảm ứng");
        if (h_.wheel_run) add("motor", "Bánh xe");
        if (h_.led_blink) add("led", "Đèn LED");
        // Ket qua lan truoc (de trang hien "lan kiem tra gan nhat")
        std::string last = Settings("selftest").GetString("last");
        for (auto& it : items_) {
            auto p = last.find(it.key + "=");
            if (p == std::string::npos) continue;
            p += it.key.size() + 1;
            auto e = last.find(';', p);
            it.r = last.substr(p, e == std::string::npos ? std::string::npos : e - p);
        }
    }

    std::string Last() const { return Settings("selftest").GetString("last"); }

    // ------------------------------------------------------------------ tu dong
    bool StartAuto() {
        if (running_.exchange(true)) return false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& it : items_) it.r = it.d = it.fix = "";
            part_.clear();
        }
        if (h_.stop) h_.stop();
        // Stack trong RAM noi: task nay ghi NVS (Settings) — stack PSRAM se panic khi ghi flash
        if (xTaskCreate([](void* a) {
                static_cast<RobotSelfTest*>(a)->RunAuto();
                vTaskDelete(nullptr);
            }, "selftest", 4096, this, 3, nullptr) != pdPASS) {
            running_ = false;
            return false;
        }
        return true;
    }

    // ------------------------------------------------------------------ tung bo phan
    std::string Part(const std::string& part, const std::string& act) {
        if (running_) return "Đang kiểm tra tự động, chờ xong đã";
        {
            std::lock_guard<std::mutex> lock(mutex_);
            part_ = part == "end" ? "" : part;
            part_t0_ms_ = NowMs();
        }
        if (part == "end") {
            if (h_.hide) h_.hide();
            return "";
        }
        if (part == "spk") {
            Application::GetInstance().PlaySound(Lang::Sounds::OGG_POPUP);
            Show("LOA", "Tít tít…\nBạn có nghe thấy không?", 0, 6000);
        } else if (part == "mic" && h_.mic_stats) {
            h_.mic_stats();
            Show("MIC", "Vỗ tay đi!", 0, 30000);
        } else if (part == "tof" && h_.tof_redetect) {
            if (!h_.tof_redetect() && (Sleep(400), !h_.tof_redetect())) {
                Show("KHOẢNG CÁCH", "Không thấy cảm biến", 0x8000, 6000);
                return "Không thấy cảm biến khoảng cách. " + h_.tof_fix;
            }
            Show("KHOẢNG CÁCH", "Đưa tay lại gần cảm biến", 0, 30000);
        } else if (part == "oled" && h_.has_oled) {
            if (h_.has_oled() && h_.oled_text) h_.oled_text("KIEM TRA", "TEST OK");
            Show("MÀN PHỤ OLED", "Nhìn màn phụ:\ncó chữ TEST OK không?", 0, 8000);
        } else if (part == "cam" && h_.camera_ok) {
            Show("CAMERA", "Cười lên nào!", 0, 4000);
        } else if (part == "lcd") {
            if (h_.color_screen) {
                if (h_.show) h_.show("", "", 0, 12000, true);
            } else {
                Show("KIỂM TRA MÀN", "Chữ rõ, không\nbị lệch là tốt", 0, 12000);
            }
        } else if (part == "touch" && h_.touch) {
            touches_ = 0;
            Show("CẢM ỨNG", "Chạm vào cảm biến", 0, 30000);
        } else if (part == "motor" && h_.wheel_run) {
            return Motor(act);
        } else if (part == "led" && h_.led_blink) {
            h_.led_blink(6000);
            Show("ĐÈN LED", "Đèn đang nhấp nháy", 0, 6000);
        } else {
            std::lock_guard<std::mutex> lock(mutex_);
            part_.clear();
            return "bad part";
        }
        return "";
    }

    void SetResult(const std::string& key, const std::string& r) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& it : items_) {
                if (it.key != key) continue;
                it.r = r;
                it.d = r == "ok" ? "Bạn đã xác nhận" : "Bạn báo lỗi";
                if (r == "ok") Show(it.name, "Tốt ✓", 0x0320, 2000);
                else Show(it.name, "Có lỗi ✗", 0x8000, 2000);
            }
            if (part_ == key) part_.clear();
        }
        Save();
    }

    // Cham cam bien: dang thu cam ung thi tinh la dat, board khong lam viec thuong ngay (bat/tat hoi thoai)
    bool OnTouch() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (part_ != "touch" || NowMs() - part_t0_ms_ > 60000) return false;
        }
        touches_++;
        Show("Hihi, nhột quá!", "Cảm ứng tốt ✓", 0x0320, 2500);
        SetResult("touch", "ok");
        return true;
    }

    cJSON* Json() {
        cJSON* j = cJSON_CreateObject();
        cJSON_AddStringToObject(j, "type", "test");
        cJSON_AddBoolToObject(j, "running", running_);
        cJSON_AddBoolToObject(j, "color", h_.color_screen);
        cJSON_AddStringToObject(j, "touch_where", h_.touch_where.c_str());
        std::string part;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            part = part_;
            cJSON_AddStringToObject(j, "cur", cur_.c_str());
            cJSON_AddStringToObject(j, "part", part_.c_str());
            cJSON* arr = cJSON_AddArrayToObject(j, "items");
            for (auto& it : items_) {
                cJSON* o = cJSON_CreateObject();
                cJSON_AddStringToObject(o, "k", it.key.c_str());
                cJSON_AddStringToObject(o, "n", it.name.c_str());
                cJSON_AddStringToObject(o, "r", it.r.c_str());
                cJSON_AddStringToObject(o, "d", it.d.c_str());
                cJSON_AddStringToObject(o, "fix", it.fix.c_str());
                cJSON_AddItemToArray(arr, o);
            }
        }
        // So do truc tiep cho bai thu dang mo
        if (h_.mic_level) cJSON_AddNumberToObject(j, "mic", h_.mic_level());
        if (h_.tof_redetect) {
            bool present = part == "tof" || !h_.tof_present ? h_.tof_redetect() : h_.tof_present();
            int mm = h_.tof_mm ? h_.tof_mm() : -1;
            cJSON_AddBoolToObject(j, "tof", present);
            cJSON_AddNumberToObject(j, "tof_mm", mm);
            cJSON_AddBoolToObject(j, "tof_stale", h_.tof_stale && h_.tof_stale());
            if (part == "tof" && present) {
                char b[48];
                if (mm >= 255) snprintf(b, sizeof(b), "Không có gì phía trước");
                else snprintf(b, sizeof(b), "%d mm", mm);
                Show("KHOẢNG CÁCH", b, 0, 3000);
            }
        }
        cJSON_AddNumberToObject(j, "touches", touches_);
        if (h_.wheel_cfg) {
            bool l = false, r = false, s = false;
            h_.wheel_cfg(&l, &r, &s);
            cJSON_AddBoolToObject(j, "inv_l", l);
            cJSON_AddBoolToObject(j, "inv_r", r);
            cJSON_AddBoolToObject(j, "swap", s);
        }
        return j;
    }

private:
    struct Item { std::string key, name, r, d, fix; };
    Hooks h_;
    std::vector<Item> items_;
    std::mutex mutex_;
    std::atomic<bool> running_{false};
    std::string cur_;    // muc dang chay (tu dong), bao ve boi mutex_
    std::string part_;   // bo phan dang thu tay, bao ve boi mutex_
    int64_t part_t0_ms_ = 0;
    std::atomic<int> touches_{0};
    int last_wheel_ = 0;   // 0 trai, 1 phai (banh vua cho quay thu)

    static int64_t NowMs() { return esp_timer_get_time() / 1000; }
    static void Sleep(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
    void Show(const std::string& t, const std::string& b, uint16_t bg, int ms) {
        if (h_.show) h_.show(t, b, bg, ms, false);
    }
    bool Has(const char* key) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& it : items_)
            if (it.key == key) return true;
        return false;
    }

    void Set(const char* key, const char* r, const std::string& d, const std::string& fix = "") {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& it : items_) {
            if (it.key != key) continue;
            it.r = r;
            it.d = d;
            it.fix = fix;
        }
    }

    void Save() {
        std::string s;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& it : items_) {
                if (it.r.empty()) continue;
                s += it.key + "=" + it.r + ";";
            }
        }
        Settings("selftest", true).SetString("last", s);
    }

    std::string Motor(const std::string& act) {
        if (act == "left" || act == "right") {
            last_wheel_ = act == "right";
            h_.wheel_run(last_wheel_, 1000);
            Show(last_wheel_ ? "BÁNH PHẢI" : "BÁNH TRÁI", "Đang quay tiến…", 0, 1500);
            return "";
        }
        if (act == "invert") {   // banh vua quay bi nguoc chieu
            if (h_.wheel_invert) h_.wheel_invert(last_wheel_);
            return "";
        }
        if (act == "swap") {   // quay nham ben: doi trai <-> phai
            if (h_.wheel_swap) h_.wheel_swap();
            return "";
        }
        Show("BÁNH XE", "Nhấc robot lên\nrồi bấm chạy thử", 0, 30000);
        return "";
    }

    void Step(const char* key, const char* name, int i, int n) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cur_ = key;
        }
        char b[48];
        snprintf(b, sizeof(b), "Đang kiểm tra… %d/%d", i, n);
        Show(name, b, 0, 5000);
    }

    void RunAuto() {
        const int N = 3 + (h_.tof_redetect ? 1 : 0) + (h_.mic_stats ? 1 : 0) + (h_.camera_ok ? 1 : 0);
        int n = 0;
        // 1. Bo nho
        Step("mem", "Bộ nhớ", ++n, N);
        {
            size_t psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
            uint32_t flash = 0;
            esp_flash_get_size(nullptr, &flash);
            char b[64];
            snprintf(b, sizeof(b), "PSRAM %u MB, flash %u MB", unsigned((psram + (1 << 19)) >> 20), unsigned(flash >> 20));
            if (psram >= 4u << 20) Set("mem", "ok", b);
            else Set("mem", "bad", b, "Bộ nhớ PSRAM thiếu hoặc hỏng: board cần là ESP32-S3 N16R8.");
            Sleep(300);
        }
        // 2. WiFi
        Step("wifi", "WiFi", ++n, N);
        {
            wifi_ap_record_t ap = {};
            if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
                const int r = ap.rssi;
                const char* w = r >= -55 ? "rất mạnh" : r >= -65 ? "mạnh" : r >= -75 ? "trung bình" : "yếu";
                char b[64];
                snprintf(b, sizeof(b), "Sóng %s (%d dBm)", w, r);
                Set("wifi", "ok", b, r < -75 ? "Sóng yếu: để robot gần bộ phát WiFi hơn." : "");
            } else {
                Set("wifi", "bad", "Chưa kết nối WiFi", "Vào tab Cài đặt để cài lại WiFi.");
            }
            Sleep(300);
        }
        // 3. Cam bien khoang cach
        if (h_.tof_redetect) {
            Step("tof", "Khoảng cách", ++n, N);
            bool present = h_.tof_redetect();
            if (!present) {   // V1: task robot thu nhan lai trong vai chuc ms
                Sleep(400);
                present = h_.tof_redetect();
            }
            if (!present) {
                Set("tof", "bad", "Không thấy cảm biến", h_.tof_fix);
            } else {
                int ok0 = h_.tof_reads ? h_.tof_reads() : 0;
                Sleep(600);
                int got = h_.tof_reads ? h_.tof_reads() - ok0 : 10;
                if (got < 3 || (h_.tof_stale && h_.tof_stale())) {
                    Set("tof", "bad", "Mất tín hiệu, đọc lỗi liên tục", "Dây SDA/SCL bị lỏng hoặc chập chờn. " + h_.tof_fix);
                } else {
                    int mm = h_.tof_mm ? h_.tof_mm() : 255;
                    char b[48];
                    if (mm >= 255) snprintf(b, sizeof(b), "Đo được, phía trước trống");
                    else snprintf(b, sizeof(b), "Đo được %d mm", mm);
                    Set("tof", "ok", b);
                }
            }
        }
        // 4. OLED phu (khong bat buoc)
        if (h_.has_oled) {
            if (h_.has_oled()) {
                if (h_.oled_text) h_.oled_text("KIEM TRA", "OLED OK");
                Set("oled", "ok", "Có, đang hiện chữ OLED OK");
            } else {
                Set("oled", "none", "Không lắp (không bắt buộc)");
            }
        }
        // 5. Mic
        bool mic_ok = false;
        int base_peak = 0;
        if (h_.mic_stats) {
            Step("mic", "Mic", ++n, N);
            h_.mic_stats();
            Sleep(1000);
            auto s = h_.mic_stats();
            base_peak = s.peak;
            if (s.frames == 0) {
                Set("mic", "man", "Mic đang bận, hãy tự thử");
            } else if (s.spread <= 2) {
                Set("mic", "bad", "Không có tín hiệu", h_.mic_fix);
            } else {
                mic_ok = true;
                Set("mic", "ok", "Có tín hiệu");
            }
        }
        // 6. Loa: phat tieng, xem mic co nghe thay khong
        Step("spk", "Loa", ++n, N);
        if (!mic_ok) {
            Set("spk", "man", "Không tự kiểm tra được, hãy tự thử");
        } else {
            h_.mic_stats();
            Application::GetInstance().PlaySound(Lang::Sounds::OGG_POPUP);
            Sleep(1200);
            auto s = h_.mic_stats();
            if (s.peak > std::max(base_peak * 3, 2500)) Set("spk", "ok", "Mic nghe được tiếng loa");
            else Set("spk", "man", "Không chắc, hãy tự thử loa");
        }
        // 7. Camera
        if (h_.camera_ok) {
            Step("cam", "Camera", ++n, N);
            if (h_.camera_ok()) Set("cam", "ok", "Chụp được ảnh");
            else Set("cam", "bad", "Không thấy camera", "Kiểm tra cáp camera cắm chặt, đúng chiều, rồi khởi động lại robot.");
        }
        // 8. Can nguoi thu
        Set("lcd", "man", h_.color_screen ? "Cần bạn nhìn để xác nhận màu" : "Cần bạn nhìn để xác nhận");
        if (h_.touch) Set("touch", "man", "Cần bạn chạm thử");
        if (h_.wheel_run) Set("motor", "man", "Cần nhấc robot lên để thử");
        if (h_.led_blink) Set("led", "man", "Cần bạn nhìn đèn");
        Sleep(300);

        Save();
        // Tom tat tren man robot
        std::string bad;
        int nbad = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (auto& it : items_) {
                if (it.r != "bad") continue;
                nbad++;
                bad += "✗ " + it.name + "\n";
            }
            cur_.clear();
        }
        if (nbad == 0) Show("Tất cả tốt!", "Thử thêm phần còn lại\ntrên điện thoại", 0x0320, 10000);
        else Show("Có " + std::to_string(nbad) + " lỗi", bad + "Xem cách sửa trên điện thoại", 0x8000, 12000);
        running_ = false;
        ESP_LOGI("SelfTest", "done: %s", Last().c_str());
    }
};
