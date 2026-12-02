"""
格级校准程序: 输出每格中心 LAB 值
用法:
  1. 屏幕铺满一种元素 (如全墙 #)
  2. 运行此脚本
  3. 串口输出每格 LAB，复制保存
  4. 换下一种元素，重复
输出格式:
  R<行> C<列> L=<l> A=<a> B=<b>
"""
import sensor, image, time
from machine import UART

sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_brightness(880)
sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.set_gainceiling(16)
sensor.set_framerate(60)
sensor.skip_frames(time=20)
sensor.set_vflip(0)
sensor.skip_frames(time=200)
sensor.set_hmirror(0)
sensor.skip_frames(time=200)

MAP_ROWS = 12
MAP_COLS = 16

# 四角坐标 (与主程序一致)
FIXED_CORNERS = [
    (31, 44),    # 左上
    (260, 45),   # 右上
    (263, 207),  # 右下
    (31, 214),   # 左下
]


def get_pixel_lab(img, x, y):
    try:
        pixel = img.get_pixel(x, y)
        r, g, b = pixel[0], pixel[1], pixel[2]
        r_norm = r / 255.0
        g_norm = g / 255.0
        b_norm = b / 255.0
        if r_norm > 0.04045:
            r_lin = ((r_norm + 0.055) / 1.055) ** 2.4
        else:
            r_lin = r_norm / 12.92
        if g_norm > 0.04045:
            g_lin = ((g_norm + 0.055) / 1.055) ** 2.4
        else:
            g_lin = g_norm / 12.92
        if b_norm > 0.04045:
            b_lin = ((b_norm + 0.055) / 1.055) ** 2.4
        else:
            b_lin = b_norm / 12.92
        x_val = (r_lin * 0.4124564 + g_lin * 0.3575761 + b_lin * 0.1804375) / 0.95047
        y_val = (r_lin * 0.2126729 + g_lin * 0.7151522 + b_lin * 0.0721750) / 1.00000
        z_val = (r_lin * 0.0193339 + g_lin * 0.1191920 + b_lin * 0.9503041) / 1.08883

        def f(t):
            if t > 0.008856:
                return t ** (1.0 / 3.0)
            return 7.787 * t + 16.0 / 116.0

        l_val = 116.0 * f(y_val) - 16.0
        a_val = 500.0 * (f(x_val) - f(y_val))
        b_val = 200.0 * (f(y_val) - f(z_val))
        return (int(l_val), int(a_val), int(b_val))
    except:
        return (0, 0, 0)


def compute_perspective_coeffs(corners):
    x0, y0 = float(corners[0][0]), float(corners[0][1])
    x1, y1 = float(corners[1][0]), float(corners[1][1])
    x2, y2 = float(corners[2][0]), float(corners[2][1])
    x3, y3 = float(corners[3][0]), float(corners[3][1])
    dx1 = x1 - x2
    dx2 = x3 - x2
    dx3 = x0 - x1 + x2 - x3
    dy1 = y1 - y2
    dy2 = y3 - y2
    dy3 = y0 - y1 + y2 - y3
    det = dx1 * dy2 - dx2 * dy1
    if abs(det) < 1e-9 or (abs(dx3) < 1e-9 and abs(dy3) < 1e-9):
        g = 0.0
        h = 0.0
    else:
        g = (dx3 * dy2 - dx2 * dy3) / det
        h = (dx1 * dy3 - dx3 * dy1) / det
    a = x1 * (g + 1.0) - x0
    b = x3 * (h + 1.0) - x0
    c = x0
    d = y1 * (g + 1.0) - y0
    e = y3 * (h + 1.0) - y0
    f = y0
    return (a, b, c, d, e, f, g, h)


PERSP = compute_perspective_coeffs(FIXED_CORNERS)
_A, _B, _C, _D, _E, _F, _G, _H = PERSP


def map_uv_to_src(u, v):
    den = _G * u + _H * v + 1.0
    if abs(den) < 1e-9:
        den = 1e-9
    return (_A * u + _B * v + _C) / den, (_D * u + _E * v + _F) / den


f = open("/sd/cal_log.txt", "w")

# 先跳过几帧稳定曝光
for _ in range(30):
    sensor.snapshot()

img = sensor.snapshot()

print("=== CALIBRATION START ===")
print("# format: R<row> C<col> L=<l> A=<a> B=<b>")
f.write("# format: R<row> C<col> L=<l> A=<a> B=<b>\n")

for row in range(MAP_ROWS):
    for col in range(MAP_COLS):
        u = (col + 0.5) / MAP_COLS
        v = (row + 0.5) / MAP_ROWS
        sx, sy = map_uv_to_src(u, v)
        cx, cy = int(round(sx)), int(round(sy))

        # 中心 3×3 平均, 更稳定
        labs = []
        for dx in range(-1, 2):
            for dy in range(-1, 2):
                l, a, b = get_pixel_lab(img, cx + dx, cy + dy)
                labs.append((l, a, b))

        l_avg = sum(x[0] for x in labs) // len(labs)
        a_avg = sum(x[1] for x in labs) // len(labs)
        b_avg = sum(x[2] for x in labs) // len(labs)

        line = "R%d C%d L=%d A=%d B=%d" % (row, col, l_avg, a_avg, b_avg)
        print(line)
        f.write(line + "\n")

        # 画采样点
        img.draw_circle(cx, cy, 2, color=(0, 255, 0), fill=True)

# 画四角参考
for x, y in FIXED_CORNERS:
    img.draw_circle(int(x), int(y), 4, color=(255, 0, 0))

print("=== CALIBRATION END ===")
print("File: /sd/cal_log.txt")
f.close()
