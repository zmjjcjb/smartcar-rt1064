"""
camera1_map 格级校准版 — 每格保存 5 种元素的 LAB 参考值
分类时取最近邻, 解决 LED 屏幕中心亮/边缘暗导致的色差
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
clock = time.clock()

uart = UART(2, 9600)
CMD_SCAN = b'\x01'
CMD_RESEND = b'\x02'
mode = 0

MAP_ROWS = 12
MAP_COLS = 16
EMPTY, WALL, BOX, TARGET, EXPLOSION = 0, 1, 2, 3, 4

FIXED_CORNERS = [(31, 44), (260, 45), (263, 207), (31, 214)]

"""============================================================
格级校准数据, 格式: [(elem,L,A,B), ...]  <-- 每格 5 组参考值
============================================================"""


def classify_cell(row, col, l, a, b):
    """最近邻: 与该格 5 种元素的参考 LAB 比对, 取距离最小的"""
    refs = CALIB[(row, col)]
    best_e = EMPTY
    best_d = 999999
    for eid, rl, ra, rb in refs:
        dl = l - rl
        da = a - ra
        db = b - rb
        # A/B 权重 2x (颜色区分度比亮度重要)
        d = dl * dl + (da * da + db * db) * 2
        if d < best_d:
            best_d = d
            best_e = eid
    return best_e


game_map = [[EMPTY] * MAP_COLS for _ in range(MAP_ROWS)]
map_ready = False


def get_pixel_lab(img, x, y):
    try:
        pixel = img.get_pixel(x, y)
        r, g, b = float(pixel[0]), float(pixel[1]), float(pixel[2])
        rn = r / 255.0
        gn = g / 255.0
        bn = b / 255.0
        r_lin = ((rn + 0.055) / 1.055) ** 2.4 if rn > 0.04045 else rn / 12.92
        g_lin = ((gn + 0.055) / 1.055) ** 2.4 if gn > 0.04045 else gn / 12.92
        b_lin = ((bn + 0.055) / 1.055) ** 2.4 if bn > 0.04045 else bn / 12.92
        x_val = 1.0 / 0.95047 * (0.4124564 * r_lin + 0.3575761 * g_lin + 0.1804375 * b_lin)
        y_val = 0.2126729 * r_lin + 0.7151522 * g_lin + 0.0721750 * b_lin
        z_val = 1.0 / 1.08883 * (0.0193339 * r_lin + 0.1191920 * g_lin + 0.9503041 * b_lin)
        if y_val > 0.008856:
            fy = y_val ** (1.0 / 3.0)
        else:
            fy = 7.787 * y_val + 16.0 / 116.0
        l_val = 116.0 * fy - 16.0
        a_val = 500.0 * (((x_val / 0.95047) ** (1.0 / 3.0) if x_val / 0.95047 > 0.008856 else 7.787 * (x_val / 0.95047) + 16.0 / 116.0) - fy)
        b_val = 200.0 * (fy - ((z_val / 1.08883) ** (1.0 / 3.0) if z_val / 1.08883 > 0.008856 else 7.787 * (z_val / 1.08883) + 16.0 / 116.0))
        return (int(l_val), int(a_val), int(b_val))
    except:
        return (0, 0, 0)


def compute_perspective_coeffs(corners):
    x0, y0 = float(corners[0][0]), float(corners[0][1])
    x1, y1 = float(corners[1][0]), float(corners[1][1])
    x2, y2 = float(corners[2][0]), float(corners[2][1])
    x3, y3 = float(corners[3][0]), float(corners[3][1])
    dx1, dy1 = x1 - x2, y1 - y2
    dx2, dy2 = x3 - x2, y3 - y2
    dx3, dy3 = x0 - x1 + x2 - x3, y0 - y1 + y2 - y3
    det = dx1 * dy2 - dx2 * dy1
    if abs(det) < 1e-9 or (abs(dx3) < 1e-9 and abs(dy3) < 1e-9):
        g, h = 0.0, 0.0
    else:
        g = (dx3 * dy2 - dx2 * dy3) / det
        h = (dx1 * dy3 - dx3 * dy1) / det
    return (x1 * (g + 1.0) - x0, x3 * (h + 1.0) - x0, x0,
            y1 * (g + 1.0) - y0, y3 * (h + 1.0) - y0, y0, g, h)


PERSP = compute_perspective_coeffs(FIXED_CORNERS)
_A, _B, _C, _D, _E, _F, _G, _H = PERSP


def cell_center_src(col, row):
    u = (col + 0.5) / MAP_COLS
    v = (row + 0.5) / MAP_ROWS
    den = _G * u + _H * v + 1.0
    if abs(den) < 1e-9:
        den = 1e-9
    return (_A * u + _B * v + _C) / den, (_D * u + _E * v + _F) / den


def build_map(img):
    global map_ready
    img_w, img_h = img.width(), img.height()
    for row in range(MAP_ROWS):
        for col in range(MAP_COLS):
            sx, sy = cell_center_src(col, row)
            cx, cy = int(round(sx)), int(round(sy))
            labs = []
            for dx in range(-1, 2):
                for dy in range(-1, 2):
                    l, a, b = get_pixel_lab(img, cx + dx, cy + dy)
                    labs.append((l, a, b))
            # 取 3x3 中心平均
            l_avg = sum(x[0] for x in labs) // len(labs)
            a_avg = sum(x[1] for x in labs) // len(labs)
            b_avg = sum(x[2] for x in labs) // len(labs)
            game_map[row][col] = classify_cell(row, col, l_avg, a_avg, b_avg)
    for col in range(MAP_COLS):
        game_map[0][col] = WALL
        game_map[MAP_ROWS - 1][col] = WALL
    for row in range(MAP_ROWS):
        game_map[row][0] = WALL
        game_map[row][MAP_COLS - 1] = WALL
    map_ready = True


_MAP_CHAR = {EMPTY: '-', WALL: '#', BOX: '$', TARGET: '.', EXPLOSION: '*'}


def map_row_str(row):
    return "".join(_MAP_CHAR.get(game_map[row][c], '?') for c in range(MAP_COLS))


def map_to_str():
    return "\n".join(map_row_str(r) for r in range(MAP_ROWS))


def uart_send_line(payload):
    uart.write("@%s\r\n" % payload)


def send_map_to_mcu():
    if not map_ready:
        uart_send_line("ERR")
        return
    uart_send_line("S")
    for r in range(MAP_ROWS):
        uart_send_line(map_row_str(r))
    uart_send_line("E")
    print("[UART] map sent")
    print(map_to_str())


def draw_debug(img):
    for i in range(4):
        x1, y1 = FIXED_CORNERS[i]
        x2, y2 = FIXED_CORNERS[(i + 1) % 4]
        img.draw_line(int(x1), int(y1), int(x2), int(y2), color=(0, 255, 0), thickness=2)
    for x, y in FIXED_CORNERS:
        img.draw_circle(int(x), int(y), 4, color=(255, 0, 0))
    if map_ready:
        for i, line in enumerate(map_to_str().split("\n")):
            img.draw_string(2, 150 + i * 8, line, color=(255, 255, 255), scale=1)


def poll_uart_cmd():
    global mode
    if not uart.any():
        return
    cmd = uart.read(1)
    try:
        uart.write("@ACK\r\n")
    except:
        pass
    if cmd == CMD_SCAN:
        mode = 1
    elif cmd == CMD_RESEND:
        mode = 2


print("[Camera1] calib version")
print("CORNERS:", FIXED_CORNERS)
try:
    uart.write("@BOOT\r\n")
except:
    pass

frame_count = 0
status_text = "IDLE"

while True:
    clock.tick()
    img = sensor.snapshot()
    poll_uart_cmd()
    if mode == 1:
        status_text = "SCAN..."
        build_map(img)
        send_map_to_mcu()
        status_text = "SENT"
        mode = 0
    elif mode == 2:
        if map_ready:
            send_map_to_mcu()
            status_text = "RESENT"
        else:
            uart_send_line("ERR")
            status_text = "NOMAP"
        mode = 0
    draw_debug(img)
    img.draw_string(10, 10, "CALIB " + status_text, color=(0, 255, 255), scale=1)
    img.draw_string(200, 10, "FPS:%.1f" % clock.fps(), color=(255, 255, 255), scale=1)
    frame_count += 1
