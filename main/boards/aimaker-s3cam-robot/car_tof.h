#pragma once
// TOF050C (VL6180X, I2C 0x29): do khoang cach 0-255 mm.
// Che do bao ve (NVS "tof"/"mode", chinh tren trang web):
//   1 = vat can: cam bien nhin thang, xe dang tien ma vat < obstacle_mm thi dung
//   2 = mep ban: cam bien chuc xuong o mui xe, khong thay mat ban (> edge_mm) thi dung + lui
//   0 = tat, chi do khoang cach
// Driver lay tu robot aimaker (robot_controller.cc).

#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <algorithm>
#include <atomic>
#include <mutex>
#include <string>
#include <vector>

#include "car_motor.h"
#include "mcp_server.h"
#include "settings.h"

class CarTof {
public:
    struct Config {
        int mode = TOF_GUARD_MODE;
        int obstacle_mm = TOF_OBSTACLE_MM;
        int edge_mm = TOF_EDGE_MM;
    };

    // bus == nullptr: khong co cam bien (van tra ve trang thai cho trang web)
    CarTof(i2c_master_bus_handle_t bus, CarMotor* motor) : motor_(motor) {
        Settings s("tof", false);
        config_.mode = std::clamp<int>(s.GetInt("mode", config_.mode), 0, 2);
        config_.obstacle_mm = std::clamp<int>(s.GetInt("obst", config_.obstacle_mm), 30, 250);
        config_.edge_mm = std::clamp<int>(s.GetInt("edge", config_.edge_mm), 20, 200);

        bus_ = bus;
        if (bus == nullptr) {
            ESP_LOGW(kTag, "no robot I2C bus - TOF off");
            return;
        }
        if (Init(bus)) {
            Start();
        } else {
            ESP_LOGW(kTag, "TOF050C (VL6180X) not found at 0x29 - guard off (cam lai day: tu nhan lai)");
        }

        McpServer::GetInstance().AddTool("self.car.get_distance",
            "Doc khoang cach (mm) cam bien TOF o mui xe robot. 255 = khong co gi trong tam do.",
            PropertyList(),
            [this](const PropertyList&) -> ToolResult {
                if (!Redetect()) return std::unexpected("Khong thay cam bien TOF050C: kiem tra day SDA 38, SCL 21, nguon 3V3");
                return distance_mm_.load();
            });
        McpServer::GetInstance().AddTool("self.car.calibrate_edge",
            "Do mat ban va bat che do chong roi mep ban: robot dung yen tren ban, cam bien chuc xuong mat ban. "
            "Dung khi nguoi dung noi 'do mat ban', 'cai dat chong roi', 'hoc mat ban'. Tra ve ket qua de doc cho nguoi dung.",
            PropertyList(), [this](const PropertyList&) -> ToolResult { return CalibrateEdge(); });
        McpServer::GetInstance().AddTool("self.car.set_guard",
            "Bat/tat bao ve cua cam bien TOF. mode: off (tat), obstacle (tranh vat can phia truoc), edge (chong roi mep ban).",
            PropertyList({Property("mode", kPropertyTypeString)}),
            [this](const PropertyList& p) -> ToolResult {
                std::string m = p["mode"].value<std::string>();
                Config c = GetConfig();
                c.mode = m == "off" ? 0 : m == "obstacle" ? 1 : m == "edge" ? 2 : -1;
                if (c.mode < 0) return std::unexpected("mode: off/obstacle/edge");
                SetConfig(c);
                return true;
            });
    }

    bool present() const { return present_; }

    // Cam bien chua thay (day long luc bat may, vua cam lai): thu nhan lai, toi da 1 lan/giay.
    // Goi tu trang web / lenh giong noi / tu kiem tra. Tra ve true neu dang co cam bien.
    bool Redetect() {
        if (present_) return true;
        if (bus_ == nullptr) return false;
        std::lock_guard<std::mutex> lock(redetect_mutex_);
        if (present_) return true;
        const int64_t now = esp_timer_get_time() / 1000;
        if (now - last_redetect_ms_ < 1000) return false;
        last_redetect_ms_ = now;
        if (dev_ != nullptr) {
            i2c_master_bus_rm_device(dev_);
            dev_ = nullptr;
        }
        if (!Init(bus_)) return false;
        ESP_LOGI(kTag, "TOF050C found again");
        Start();
        return true;
    }
    int distance_mm() const { return distance_mm_; }
    int guard_stops() const { return stops_; }
    Config GetConfig() const { return config_; }
    void SetConfig(Config c) {
        c.mode = std::clamp(c.mode, 0, 2);
        c.obstacle_mm = std::clamp(c.obstacle_mm, 30, 250);
        c.edge_mm = std::clamp(c.edge_mm, 20, 200);
        config_ = c;
        Settings s("tof", true);
        s.SetInt("mode", c.mode);
        s.SetInt("obst", c.obstacle_mm);
        s.SetInt("edge", c.edge_mm);
    }

    // Dat robot dung yen tren ban: do mat ban 1 giay, nguong = mat ban + 25 mm, bat che do chong roi.
    std::string CalibrateEdge() {
        if (!Redetect()) return "Không thấy cảm biến TOF050C, kiểm tra dây SDA 38, SCL 21 và nguồn 3V3";
        std::vector<int> v;
        for (int i = 0; i < 25; i++) {
            vTaskDelay(pdMS_TO_TICKS(40));
            int d = distance_mm_;
            if (d >= 0 && d < 255) v.push_back(d);
        }
        if (v.size() < 15) return "Cảm biến không thấy mặt bàn. Hãy để cảm biến chúc xuống, cách mặt bàn dưới 15 cm, rồi đo lại";
        std::sort(v.begin(), v.end());
        const int floor = v[v.size() / 2];
        if (v[v.size() * 4 / 5] - v[v.size() / 5] > 15) return "Số đo đang dao động, hãy để robot đứng yên trên bàn rồi đo lại";
        Config c = GetConfig();
        c.mode = 2;
        c.edge_mm = std::clamp(floor + 25, 20, 200);
        SetConfig(c);
        Settings("tof", true).SetInt("floor", floor);
        ESP_LOGI(kTag, "edge calibrated: floor %d mm -> edge %d mm", floor, c.edge_mm);
        char b[160];
        snprintf(b, sizeof(b), "Mặt bàn cách cảm biến %d mm. Đã bật chống rơi: đo xa hơn %d mm là robot dừng và lùi lại", floor, c.edge_mm);
        return b;
    }
    int floor_mm() const { return Settings("tof").GetInt("floor", -1); }

private:
    static constexpr const char* kTag = "CarTof";
    static constexpr uint8_t kAddr = 0x29;
    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t dev_ = nullptr;
    CarMotor* motor_;
    std::atomic<bool> present_{false};
    std::mutex redetect_mutex_;
    int64_t last_redetect_ms_ = 0;

    void Start() {
        last_ok_ms_ = esp_timer_get_time() / 1000;
        present_ = true;
        ESP_LOGI(kTag, "TOF050C ready, guard mode %d", config_.mode);
        xTaskCreate([](void* arg) { static_cast<CarTof*>(arg)->Loop(); }, "car_tof", 3072, this, 5, nullptr);
    }
    Config config_;   // int fields, read/written whole by one task each: good enough here
    std::atomic<int> distance_mm_{255};
    std::atomic<int> stops_{0};
    std::atomic<int> ok_{0}, fail_{0};   // so lan do duoc / do loi (de chan doan)
public:
    int reads_ok() const { return ok_; }
    int reads_fail() const { return fail_; }
    // true khi lau khong doc duoc so do nao (day long, nhieu I2C)
    bool stale() const { return present_ && esp_timer_get_time() / 1000 - last_ok_ms_ > 500; }
private:
    std::atomic<int64_t> last_ok_ms_{0};

    bool Write(uint16_t reg, uint8_t v) {
        uint8_t b[3] = {uint8_t(reg >> 8), uint8_t(reg & 0xFF), v};
        return i2c_master_transmit(dev_, b, 3, 20) == ESP_OK;
    }
    bool Read(uint16_t reg, uint8_t* v) {
        uint8_t a[2] = {uint8_t(reg >> 8), uint8_t(reg & 0xFF)};
        return i2c_master_transmit_receive(dev_, a, 2, v, 1, 20) == ESP_OK;
    }

    bool Init(i2c_master_bus_handle_t bus) {
        if (i2c_master_probe(bus, kAddr, 50) != ESP_OK) return false;
        i2c_device_config_t cfg = {};
        cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        cfg.device_address = kAddr;
        cfg.scl_speed_hz = 100 * 1000;
        if (i2c_master_bus_add_device(bus, &cfg, &dev_) != ESP_OK) return false;
        uint8_t model = 0;
        if (!Read(0x000, &model) || model != 0xB4) {
            ESP_LOGW(kTag, "unexpected model id 0x%02X", model);
            return false;
        }
        uint8_t fresh = 0;
        Read(0x016, &fresh);
        // Thanh ghi cong khai (che do do, ngat bao xong) ghi moi lan: neu cam bien da cau hinh do lan truoc
        // ma mat thanh ghi ngat thi lan do nao cung het gio va khong bao gio dung xe.
        static const struct { uint16_t reg; uint8_t v; } kPublic[] = {
            {0x0011, 0x10}, {0x010A, 0x30}, {0x003F, 0x46}, {0x0031, 0xFF}, {0x0040, 0x00},
            {0x0041, 0x63}, {0x002E, 0x01}, {0x001B, 0x09}, {0x003E, 0x31}, {0x0014, 0x24}, {0x001C, 0x1E},
        };
        if (fresh != 1) {
            for (const auto& t : kPublic) Write(t.reg, t.v);
        }
        if (fresh == 1) {
            // ST AN4545 private + public registers (30 ms max convergence)
            static const struct { uint16_t reg; uint8_t v; } kTuning[] = {
                {0x0207, 0x01}, {0x0208, 0x01}, {0x0096, 0x00}, {0x0097, 0xFD}, {0x00E3, 0x01},
                {0x00E4, 0x03}, {0x00E5, 0x02}, {0x00E6, 0x01}, {0x00E7, 0x03}, {0x00F5, 0x02},
                {0x00D9, 0x05}, {0x00DB, 0xCE}, {0x00DC, 0x03}, {0x00DD, 0xF8}, {0x009F, 0x00},
                {0x00A3, 0x3C}, {0x00B7, 0x00}, {0x00BB, 0x3C}, {0x00B2, 0x09}, {0x00CA, 0x09},
                {0x0198, 0x01}, {0x01B0, 0x17}, {0x01AD, 0x00}, {0x00FF, 0x05}, {0x0100, 0x05},
                {0x0199, 0x05}, {0x01A6, 0x1B}, {0x01AC, 0x3E}, {0x01A7, 0x1F}, {0x0030, 0x00},
                {0x0011, 0x10}, {0x010A, 0x30}, {0x003F, 0x46}, {0x0031, 0xFF}, {0x0040, 0x00},
                {0x0041, 0x63}, {0x002E, 0x01}, {0x001B, 0x09}, {0x003E, 0x31}, {0x0014, 0x24},
                {0x001C, 0x1E}, {0x02A3, 0x00}, {0x0016, 0x00},
            };
            for (const auto& t : kTuning) {
                if (!Write(t.reg, t.v)) return false;
            }
        }
        return true;
    }

    // Mot lan do single-shot (~10-30 ms). Tra ve mm, 255 = khong co vat / loi, -1 = khong doc duoc
    int Measure() {
        if (!Write(0x018, 0x01)) return -1;  // SYSRANGE__START
        for (int i = 0; i < 20; i++) {
            vTaskDelay(pdMS_TO_TICKS(5));
            uint8_t st = 0;
            if (Read(0x04F, &st) && (st & 0x07) == 0x04) {
                uint8_t range = 255, err = 0;
                Read(0x062, &range);
                Read(0x04D, &err);
                Write(0x015, 0x07);  // clear interrupts
                return (err >> 4) != 0 ? 255 : range;
            }
        }
        Write(0x015, 0x07);
        return -1;
    }

    void Loop() {
        int hits = 0;
        while (true) {
            int d = Measure();
            if (d >= 0) { distance_mm_ = d; ok_++; last_ok_ms_ = esp_timer_get_time() / 1000; }
            else fail_++;
            Config c = config_;
            bool danger = false;
            if (c.mode == 1) danger = d >= 0 && d < c.obstacle_mm;
            // Chong roi: khong thay mat ban, hoac cam bien mat lien lac > 0,5 s thi cung dung (an toan truoc)
            if (c.mode == 2) danger = (d >= 0 && d > c.edge_mm) || stale();
            hits = (danger && motor_->IsMovingForward()) ? hits + 1 : 0;
            if (hits >= 2) {  // 2 lan lien tiep de tranh nhieu
                ESP_LOGW(kTag, "guard stop at %d mm (mode %d)", d, c.mode);
                stops_++;
                motor_->EmergencyStop();
                if (c.mode == 2) motor_->Drive(-60, -60, 300);  // lui ra khoi mep ban
                hits = 0;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
};
