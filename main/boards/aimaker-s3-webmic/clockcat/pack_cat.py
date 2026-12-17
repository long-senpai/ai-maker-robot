#!/usr/bin/env python3
"""Dong goi man cho "Meo robot" 240x240 (kit AI Maker S3, IPS 1.54"/1.3") -> clockcat.bin.

Ban 2 (2026-12-16): nen lay tu anh mau moi mau_moi.png (vong sang, the kinh, doi nui). Cac phan thay doi
(wifi, pin, gio, chu ngay, bieu tuong / nhiet do / mo ta thoi tiet) duoc xoa khoi anh roi lap nen bang
push-pull, nen luu tho RGB565 co dither (muc "bgr", 115 KB flash, khong ton them RAM).
May + nang, wifi lay tu anh mau (tach bang hieu so voi nen sach); con lai ve bang PIL.
Font: Be Vietnam Pro (SIL OFL). Dinh dang goi giong dash.bin (dung chung dashboard.h).
Can: pillow, numpy, opencv-python.
Chay: python3 pack_cat.py ; xem thu: g++ -std=c++17 -I../../common host_test.cc -o /tmp/t && /tmp/t clockcat.bin out.ppm
"""
import importlib.util, math, os, struct
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont
os.chdir(os.path.dirname(os.path.abspath(__file__)))
_s = importlib.util.spec_from_file_location("pack_dash", "../../aimaker-s3cam-robot/dashboard/pack_dash.py")
P = importlib.util.module_from_spec(_s); _s.loader.exec_module(P)

SRC_PATH = "mau_moi.png"
X0 = Y0 = 10; K = 240 / 1234          # khung trong cua anh mau 1254 -> man 240
S = 4
mx = lambda x: (x - X0) * K
my = lambda y: (y - Y0) * K
B = lambda *v: [round(q * S) for q in v]
SB, MD = "fonts/BeVietnamPro-SemiBold.ttf", "fonts/BeVietnamPro-Medium.ttf"

# ---------------- nen sach: xoa phan dong, lap bang push-pull ----------------
# (vung xoa, vung lay mau) theo toa do anh mau
ERASE = [((98, 82, 234, 186), (50, 50, 300, 215)),          # wifi
         ((930, 84, 1204, 172), (880, 50, 1228, 210)),       # pin + 100%
         ((160, 412, 1110, 700), (110, 404, 1150, 703)),     # gio (ca quang sang)
         ((350, 725, 1024, 793), (334, 720, 1074, 798)),     # chu ngay
         ((200, 868, 526, 1110), (120, 856, 578, 1138)),     # bieu tuong thoi tiet
         ((650, 880, 1014, 1030), (596, 858, 1134, 1036)),   # nhiet do
         ((655, 1030, 885, 1110), (596, 1016, 938, 1136))]   # mo ta


def pushpull(img, valid):
    if valid.min() > 0.99 or min(img.shape[:2]) <= 2:
        return img
    h, w = valid.shape
    sz = ((w + 1) // 2, (h + 1) // 2)
    a = cv2.resize(img * valid[..., None], sz, interpolation=cv2.INTER_AREA)
    v = cv2.resize(valid, sz, interpolation=cv2.INTER_AREA)
    a = a / np.maximum(v, 1e-6)[..., None]
    low = pushpull(a, (v > 1e-3).astype(np.float32))
    up = cv2.resize(low, (w, h), interpolation=cv2.INTER_LINEAR)
    return np.where(valid[..., None] > 0, img, up)


def clean_source(src):
    im = np.asarray(src, np.float32).copy()
    for (x0, y0, x1, y1), (c0, d0, c1, d1) in ERASE:
        sub = im[d0:d1, c0:c1].copy()
        valid = np.ones(sub.shape[:2], np.float32)
        valid[y0 - d0:y1 - d0, x0 - c0:x1 - c0] = 0
        f = cv2.GaussianBlur(pushpull(sub, valid), (0, 0), 6)
        im[d0:d1, c0:c1] = np.where((valid == 0)[..., None], f, sub)
    return im


SRC = Image.open(SRC_PATH).convert("RGB")
SRC_F = np.asarray(SRC, np.float32)
CLEAN_F = clean_source(SRC)


def to_screen(arr):
    """Anh mau (float, 1254) -> anh 240x240 RGB float."""
    im = Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8))
    return np.asarray(im.resize((240, 240), Image.LANCZOS, box=(X0, Y0, X0 + 1234, Y0 + 1234)), np.float32)


BAYER = np.array([[0, 8, 2, 10], [12, 4, 14, 6], [3, 11, 1, 9], [15, 7, 13, 5]], np.float32) / 16 - 0.5


def raw565(arr):
    """RGB float 240x240 -> RGB565 tho (little-endian), dither Bayer de vung sang min hon."""
    h, w = arr.shape[:2]
    d = np.tile(BAYER, (h // 4 + 1, w // 4 + 1))[:h, :w]
    r = np.clip(np.round(arr[..., 0] / 8 + d), 0, 31).astype(np.uint16)
    g = np.clip(np.round(arr[..., 1] / 4 + d), 0, 63).astype(np.uint16)
    b = np.clip(np.round(arr[..., 2] / 8 + d), 0, 31).astype(np.uint16)
    return ((r << 11) | (g << 5) | b).astype("<u2").tobytes()


BG = to_screen(CLEAN_F)


# ---------------- tach hinh khoi nen sach (hieu so) ----------------
def matte(box, gain=1.4):
    """Vung anh mau -> RGBA 240x240: alpha theo do khac nen sach, mau = phan hinh da tru nen."""
    x0, y0, x1, y1 = box
    src, bg = to_screen(SRC_F), BG
    m = np.zeros((240, 240), bool)
    m[round(my(y0)):round(my(y1)), round(mx(x0)):round(mx(x1))] = True
    diff = np.abs(src - bg).max(axis=2)
    a = np.clip(diff * gain / 255, 0, 1) * m
    # mau goc cua hinh: src = a*fg + (1-a)*bg
    fg = (src - (1 - a[..., None]) * bg) / np.maximum(a[..., None], 1e-3)
    out = np.dstack([np.clip(fg, 0, 255), a * 255]).astype(np.uint8)
    return Image.fromarray(out, "RGBA").copy()


def sprite(im, x=0, y=0):
    b = im.getchannel("A").point(lambda v: 255 if v > 6 else 0).getbbox()
    return P.sprite_bytes(im, b, x + b[0], y + b[1])


def canvas():
    im = Image.new("RGBA", (240 * S, 240 * S), (0, 0, 0, 0))
    return im, ImageDraw.Draw(im)


def down(im):
    return im.resize((240, 240), Image.LANCZOS)


# ---------------- wifi: lay tu anh mau, vach tat to xam ----------------
WIFI_C = (163, 163)                     # tam cac cung (anh mau)
def wifi(bars):
    im = matte((98, 82, 234, 186), 1.6)
    px = im.load()
    cx, cy = mx(WIFI_C[0]), my(WIFI_C[1])
    for y in range(240):
        for x in range(240):
            r, g, b, a = px[x, y]
            if not a: continue
            rad = math.hypot(x + .5 - cx, y + .5 - cy) / K   # ban kinh theo anh mau
            level = 1 if rad < 26 else 2 if rad < 52 else 3  # cham, cung trong, cung ngoai
            if bars < level:
                px[x, y] = (62, 70, 94, a)
            elif bars == 0:
                px[x, y] = (255, 80, 80, a)
    if bars == 0:   # mat mang: cham do
        for y in range(240):
            for x in range(240):
                r, g, b, a = px[x, y]
                if a and math.hypot(x + .5 - cx, y + .5 - cy) / K < 26: px[x, y] = (255, 80, 80, a)
    return sprite(im)


# ---------------- pin: vo trang ve lai, ruot ve luc chay ----------------
BAT = (948, 100, 1045, 155)             # vo pin (anh mau)
def battery():
    im, d = canvas()
    x0, y0, x1, y1 = mx(BAT[0]), my(BAT[1]), mx(BAT[2]), my(BAT[3])
    d.rounded_rectangle(B(x1 - .6, (y0 + y1) / 2 - 2.6, x1 + 1.6, (y0 + y1) / 2 + 2.6), round(1 * S), fill=(255, 255, 255, 255))
    d.rounded_rectangle(B(x0, y0, x1, y1), round(2.6 * S), outline=(255, 255, 255, 255), width=round(1.6 * S))
    return sprite(down(im))


# ---------------- bieu tuong thoi tiet ----------------
# Khung bieu tuong tren man (lay theo may + nang trong anh mau)
WX0, WY0, WX1, WY1 = mx(215), my(880), mx(510), my(1100)
OLD = (28, 181, 100, 234)               # khung cu cua cac hinh ve tay (toa do man ban 1)


def cloud(im, x, y, k=1.0, top=(255, 255, 255), bot=(176, 200, 250)):
    m = Image.new("L", im.size); d = ImageDraw.Draw(m)
    q = lambda a, b, c, e: B(x + a * k, y + b * k, x + c * k, y + e * k)
    d.ellipse(q(0, 13, 22, 35), fill=255); d.ellipse(q(12, 0, 44, 32), fill=255); d.ellipse(q(33, 14, 55, 35), fill=255)
    d.rectangle(q(11, 22, 44, 35), fill=255)
    g = Image.new("RGBA", im.size); gd = ImageDraw.Draw(g)
    a, b = round(y * S), round((y + 35 * k) * S)
    for yy in range(a, b + 1):
        t = (yy - a) / (b - a)
        gd.line([(0, yy), (im.width, yy)], fill=tuple(round(top[i] + (bot[i] - top[i]) * t) for i in range(3)) + (255,))
    g.putalpha(m); im.alpha_composite(g)


def moon(im, x, y, r):
    m = Image.new("L", im.size); d = ImageDraw.Draw(m)
    d.ellipse(B(x - r, y - r, x + r, y + r), fill=255)
    d.ellipse(B(x - r * .35, y - r * 1.25, x + r * 1.45, y + r * .55), fill=0)
    g = Image.new("RGBA", im.size, (255, 218, 110, 255)); g.putalpha(m); im.alpha_composite(g)


def drawn(kind):
    """Ve bieu tuong theo khung cu (ban 1), roi co dan vao khung moi."""
    im, d = canvas()
    if kind == "clear":
        for i in range(8):
            t = i * math.pi / 4
            p = [(64 + r * math.cos(t), 208 + r * math.sin(t)) for r in (20, 25)]
            d.line([(a * S, b * S) for a, b in p], fill=(255, 200, 10, 255), width=4 * S)
            for a, b in p: d.ellipse(B(a - 2, b - 2, a + 2, b + 2), fill=(255, 200, 10, 255))
        d.ellipse(B(49, 193, 79, 223), fill=(255, 190, 20, 255))
    elif kind == "night": moon(im, 64, 208, 23)
    elif kind == "pnight": moon(im, 78, 197, 16); cloud(im, 30, 199)
    elif kind == "cloud": cloud(im, 50, 184, .85, (150, 162, 190), (104, 118, 152)); cloud(im, 30, 198)
    elif kind == "rain":
        cloud(im, 36, 183, 1, (232, 238, 250), (140, 164, 214))
        for a in (48, 62, 76):
            d.line([(a * S, 223 * S), ((a - 4) * S, 232 * S)], fill=(80, 180, 255, 255), width=round(3.5 * S))
    elif kind == "storm":
        cloud(im, 36, 181, 1, (190, 200, 222), (104, 118, 160))
        d.polygon([(a * S, b * S) for a, b in ((66, 208), (54, 224), (62, 224), (57, 237), (74, 219), (65, 219), (71, 208))], fill=(255, 205, 30, 255))
    elif kind == "fog":
        cloud(im, 36, 180, 1, (225, 230, 242), (160, 172, 200))
        for i, y in enumerate((220, 227, 234)):
            d.rounded_rectangle(B(38 + 5 * i, y - 1.6, 92 - 5 * i, y + 1.6), 2 * S, fill=(170, 184, 214, 255))
    # co dan khung cu -> khung moi
    k = min((WX1 - WX0) / (OLD[2] - OLD[0]), (WY1 - WY0) / (OLD[3] - OLD[1]))
    src = im.crop(B(OLD[0] - 6, OLD[1] - 6, OLD[2] + 6, OLD[3] + 6))
    sw, sh = src.size
    src = src.resize((max(1, round(sw * k)), max(1, round(sh * k))), Image.LANCZOS)
    out = Image.new("RGBA", im.size, (0, 0, 0, 0))
    cx = ((WX0 + WX1) / 2 - ((OLD[0] + OLD[2]) / 2 - (OLD[0] - 6)) * k) * S
    cy = ((WY0 + WY1) / 2 - ((OLD[1] + OLD[3]) / 2 - (OLD[1] - 6)) * k) * S
    out.alpha_composite(src, (round(cx), round(cy)))
    return sprite(down(out))


def weather(kind):
    if kind == "partly":
        return sprite(matte((200, 868, 526, 1110), 1.2))
    return drawn(kind)


# ---------------- chu so gio: than trang -> xanh nhat, vien xanh, quang sang ----------------
def digits(size, pad=9, blur=3.2):
    f = ImageFont.truetype(SB, size * S)
    items = {}
    top_c, bot_c, glow_c = np.array((252, 253, 255)), np.array((168, 222, 255)), (40, 160, 255)
    asc, desc = f.getmetrics()
    for ch in "0123456789:":
        x0, y0, x1, y1 = f.getbbox(ch, anchor="ls")
        W, H = x1 - x0 + 2 * pad * S, y1 - y0 + 2 * pad * S
        ox, oy = x0 - pad * S, y0 - pad * S
        body = Image.new("L", (W, H)); ImageDraw.Draw(body).text((-ox, -oy), ch, font=f, fill=255, anchor="ls")
        edge = Image.new("L", (W, H)); ImageDraw.Draw(edge).text((-ox, -oy), ch, font=f, fill=255, anchor="ls", stroke_width=round(.8 * S))
        w, h = round(W / S), round(H / S)
        body = np.asarray(body.resize((w, h), Image.LANCZOS), np.float32) / 255
        edge = np.asarray(edge.resize((w, h), Image.LANCZOS), np.float32) / 255
        glow = np.asarray(Image.fromarray((edge * 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(blur)), np.float32) / 255 * .85
        # mau than: doc theo chieu cao chu (tu dinh so den chan so)
        top, bot = (-oy / S) - size * .72, (-oy / S)
        t = np.clip((np.arange(h)[:, None] - top) / max(1, bot - top), 0, 1)
        col = top_c[None, None, :] * (1 - t[..., None]) + bot_c[None, None, :] * t[..., None]
        col = np.broadcast_to(col, (h, w, 3))
        rim = np.clip(edge - body, 0, 1)            # vien mong mau xanh sang
        rim_c = np.array((120, 205, 255))
        a_b = np.clip(body + rim, 0, 1)
        c_b = (col * body[..., None] + rim_c * rim[..., None]) / np.maximum(a_b[..., None], 1e-3)
        a_g = glow * (1 - a_b)
        a = a_b + a_g
        c = (c_b * a_b[..., None] + np.array(glow_c) * a_g[..., None]) / np.maximum(a[..., None], 1e-3)
        im = Image.fromarray(np.dstack([np.clip(c, 0, 255), np.clip(a * 255, 0, 255)]).astype(np.uint8), "RGBA")
        items["big" + ("c" if ch == ":" else ch)] = P.sprite_bytes(im, (0, 0, w, h), round(ox / S), round(oy / S), round(f.getlength(ch) / S))
    items["bigm"] = struct.pack("<hh", round(asc / S), round(desc / S))
    return items


# ---------------- ghim dia diem ----------------
def pin():
    im, d = canvas()
    x, y, r = 4.5, 5, 4      # dinh ghim tai (x, y), ve rieng roi dat luc chay
    d.ellipse(B(x - r, y - r, x + r, y + r), fill=(255, 120, 110, 255))
    d.polygon([(a * S, b * S) for a, b in ((x - r * .82, y + r * .55), (x + r * .82, y + r * .55), (x, y + r * 2.4))], fill=(255, 120, 110, 255))
    d.ellipse(B(x - 1.5, y - 1.5, x + 1.5, y + 1.5), fill=(0, 0, 0, 0))
    return sprite(down(im))


if __name__ == "__main__":
    items = {"cat": b"2\0\0\0"}              # danh dau: dung bo cuc RenderCat (ban 2)
    items["bgr"] = raw565(BG)
    for k in P.WEATHER: items["w_" + k] = weather(k)
    for b in range(4): items["wifi%d" % b] = wifi(b)
    items["bat"] = battery()
    items["pin"] = pin()
    items.update(digits(60))
    items["DATE"] = P.font_bytes(SB, 13, P.FULL)
    items["DAT2"] = P.font_bytes(SB, 12, P.FULL)
    items["TEMP"] = P.font_bytes(SB, 34, "0123456789-°C")
    items["DESC"] = P.font_bytes(MD, 14, P.FULL)
    items["DES2"] = P.font_bytes(MD, 12, P.FULL)
    items["LUN"] = P.font_bytes(MD, 11, P.FULL)
    items["PCT"] = P.font_bytes(SB, 12, "0123456789%")
    P.write_pack(items, "clockcat.bin")
