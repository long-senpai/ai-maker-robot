// Xem thu: g++ -std=c++17 -I../../common host_test.cc -o /tmp/t && /tmp/t clockcat.bin out.ppm [icon] [day 0/1] [pin] [wday] [temp] [mo ta] [wifi] [1 = hien dia diem] [dia diem] [ten ngan]
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "dashboard.h"
int main(int c, char** v) {
    auto n = [&](int i, int d) { return c > i ? atoi(v[i]) : d; };
    FILE* f = fopen(v[1], "rb");
    std::vector<uint8_t> blob(1 << 20);
    blob.resize(fread(blob.data(), 1, blob.size(), f)); fclose(f);
    dash::Renderer R(blob.data(), blob.size());
    dash::Info in;
    in.hh = 16; in.mm = 24; in.day = 15; in.month = 12; in.year = 2026; in.lday = 7; in.lmonth = 11;
    in.icon = n(3, 1); in.is_day = n(4, 1); in.battery = n(5, -1); in.wday = n(6, 2); in.temp = n(7, 26);
    in.time_ok = in.weather_ok = in.temp > -99; in.wifi = n(9, 3);
    snprintf(in.wdesc, sizeof(in.wdesc), "%s", c > 8 ? v[8] : "Ít mây");
    in.ss = n(10, 0);
    snprintf(in.city, sizeof(in.city), "%s", c > 11 ? v[11] : "Hà Nội");
    snprintf(in.city_short, sizeof(in.city_short), "%.19s", c > 12 ? v[12] : in.city);
    std::vector<uint16_t> px(240 * 240);
    R.Render(px.data(), 240, 240, in);
    FILE* o = fopen(v[2], "wb"); fprintf(o, "P6 240 240 255\n");
    for (uint16_t p : px) { uint8_t q[3] = {uint8_t((p >> 11) * 255 / 31), uint8_t(((p >> 5) & 63) * 255 / 63), uint8_t((p & 31) * 255 / 31)}; fwrite(q, 1, 3, o); }
    fclose(o);
}
