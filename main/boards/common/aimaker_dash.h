// Man cho "Bang tin" (dong ho, thoi tiet, lich am, tam trang) dung chung Robot V1 va V2.
// Man 240x240 (dash.bin) va 160x128 (dash160.bin); goi hinh sinh bang aimaker-s3cam-robot/dashboard/pack_dash.py.
#pragma once

#include <esp_heap_caps.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <string>

#include "dashboard.h"
#include "lunar.h"
#include "robot_mood.h"
#include "weather.h"
#include "wifi_manager.h"

class DashScreen {
public:
    static bool Supports(int w, int h) { return (w == 240 && h == 240) || (w == 160 && h == 128); }

    DashScreen(const uint8_t* start, const uint8_t* end, int w, int h) : r_(start, size_t(end - start)), w_(w), h_(h) {
        cache_ = static_cast<uint16_t*>(heap_caps_malloc(size_t(w) * h * 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    }
    void SetBattery(int percent) { battery_ = percent; }
    bool ok() const { return cache_ != nullptr && r_.ok(); }

    // Chep khung hinh vao out; ve lai cache chi khi noi dung doi (toi da 1 lan/giay). Tra ve true neu khung vua doi.
    bool Draw(uint16_t* out) {
        bool changed = false;
        const time_t epoch = time(nullptr);
        if (!cached_ || epoch != epoch_) {   // gom so lieu 1 lan/giay
            epoch_ = epoch;
            dash::Info in;
            struct tm t;
            localtime_r(&epoch, &t);
            in.time_ok = epoch > 1700000000;
            if (in.time_ok) {
                in.hh = t.tm_hour; in.mm = t.tm_min; in.ss = t.tm_sec;
                in.wday = t.tm_wday; in.day = t.tm_mday; in.month = t.tm_mon + 1;
                const int key = (t.tm_year + 1900) * 10000 + (t.tm_mon + 1) * 100 + t.tm_mday;
                if (key != lunar_key_) {   // lich am: tinh lai khi sang ngay moi
                    lunar_key_ = key;
                    lunar_ = lunar::FromSolar(t.tm_mday, t.tm_mon + 1, t.tm_year + 1900);
                    tet_ = lunar::DaysToTet(t.tm_mday, t.tm_mon + 1, t.tm_year + 1900);
                }
                in.lday = lunar_.day; in.lmonth = lunar_.month; in.lleap = lunar_.leap;
                in.tet_days = tet_;
            }
            const bool cat = r_.is_cat();
            if (cat) {   // khong hien giay; in.ss = nhip 5 giay: mo ta thoi tiet <-> dia diem
                in.ss = int8_t((t.tm_sec / 5) % 2);
                in.year = t.tm_year + 1900;
                in.battery = int8_t(battery_ < 0 ? -1 : battery_ > 100 ? 100 : battery_);
            }
            auto& wifi = WifiManager::GetInstance();
            const int rssi = wifi.IsConnected() ? wifi.GetRssi() : -127;
            in.wifi = rssi >= -55 ? 3 : rssi >= -67 ? 2 : rssi >= -80 ? 1 : 0;
            auto& ws = weather::Service::Get();
            const weather::Data wd = ws.data();
            in.weather_ok = wd.ok;
            if (wd.ok) {
                in.is_day = wd.day;
                in.icon = weather::IconOf(wd.code);
                in.temp = int(std::lround(wd.temp));
                in.rain_pct = wd.rain[0];
                std::string d = weather::CodeText(wd.code);
                // Viet hoa chu dau (chu thuong tieng Viet: viet hoa bang bang nho)
                static const char* kLo[] = {"t", "í", "n", "s", "m", "c", "k"};
                static const char* kUp[] = {"T", "Í", "N", "S", "M", "C", "K"};
                for (int i = 0; i < 7; i++)
                    if (d.rfind(kLo[i], 0) == 0) { d = kUp[i] + d.substr(strlen(kLo[i])); break; }
                snprintf(in.wdesc, sizeof(in.wdesc), "%s", d.c_str());
            }
            const auto& city = ws.city_info();
            snprintf(in.city, sizeof(in.city), "%s", city.name);
            snprintf(in.city_short, sizeof(in.city_short), "%s", weather::ShortName(city).c_str());
            if (!cat) {
                auto& mood = RobotMood::Get();
                in.mood = mood.kind();
                in.mood_pct = mood.bar_pct();
                in.bond = mood.level();
            }
            if (!cached_ || memcmp(&in, &last_, sizeof(in)) != 0) {
                r_.Render(cache_, w_, h_, in);
                last_ = in;
                cached_ = true;
                changed = true;
            }
        }
        memcpy(out, cache_, size_t(w_) * h_ * 2);
        return changed;
    }

private:
    dash::Renderer r_;
    const int w_, h_;
    uint16_t* cache_ = nullptr;
    dash::Info last_;
    bool cached_ = false;
    time_t epoch_ = 0;
    int battery_ = -1;
    int lunar_key_ = 0;
    lunar::Date lunar_;
    int tet_ = 0;
};
