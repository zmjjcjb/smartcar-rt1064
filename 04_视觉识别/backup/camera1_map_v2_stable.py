"""
摄像头1 - 地图识别 + 串口 (与 main.py 同套协议风格)
无炸弹版本 — 效果稳定的基准备份

通信:
  UART(2, 9600)
  MCU → CAM: 0x01 SCAN / 0x02 RESEND
  CAM → MCU: @S + 12×(@+16字符) + @E
  字符: #墙  -空  $箱  .目标

识别: 固定四角 + 真透视 + LAB
"""
import sensor, image, time
from machine import UART

# ============================================================
# 摄像头 (brightness=880, 效果不错时的设置)
# ============================================================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_brightness(800)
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

# ============================================================
# 串口
# ============================================================
uart = UART(2, 9600)

CMD_SCAN = b'\x01'
CMD_RESEND = b'\x02'
mode = 0

# ============================================================
# 地图常量 (无 EXPLOSION)
# ============================================================
MAP_ROWS = 12
MAP_COLS = 16

EMPTY = 0
WALL = 1
BOX = 2
TARGET = 3
BOMB = 4

FIXED_CORNERS = [
    (34, 36),    # 左上 TL
    (260, 37),   # 右上 TR
    (260, 193),  # 右下 BR
    (34, 200),   # 左下 BL
]

# LAB 阈值 (效果不错的版本, 无炸弹)
THRESHOLD_YELLOW = (0, 100, -128, 0, 5, 127)
THRESHOLD_TARGET = (0, 100, 82, 127, -128, 127)
THRESHOLD_WALL   = (23, 76, -3, 39, -74, -13)
THRESHOLD_EMPTY  = (0, 59, 11, 78, -79, -128)

game_map = [[EMPTY] * MAP_COLS for _ in range(MAP_ROWS)]
map_ready = False

DEBUG_AUTO_SCAN = False
DEBUG_DRAW = True
DEBUG_DUMP_LAB = False


# ============================================================
# LAB / 分类
# ============================================================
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


def _in_thr(l, a, b, thr):
    return (thr[0] <= l <= thr[1]) and (thr[2] <= a <= thr[3]) and (thr[4] <= b <= thr[5])


def classify_pixel(l, a, b):
    """特征优先分类:
    目的地: A > 75（核心特征）
    蓝色背景: B < -85 → 空地
    黄色方块: A ∈ [-45, -15]
    墙: LAB 阈值
    其余 → 空地
    """
    # 目的地: A通道最显著的区分特征
    if a > 80:
        return TARGET
    # 蓝色背景: A>40 且 B<-85 → 空地（优先于炸弹拦截）
    if a > 40 and b < -85:
        return EMPTY
    # 黄色方块: A∈[-45,-15] 且 B>10
    if -45 <= a <= -15 and b > 10:
        return BOX
    # 炸弹: A∈[45,80]（蓝色 B<-90 已在上面拦截）
    if 45 <= a <= 80:
        return BOMB
    # 墙: LAB阈值兜底
    if _in_thr(l, a, b, THRESHOLD_WALL):
        return WALL
    # 空地
    if _in_thr(l, a, b, THRESHOLD_EMPTY):
        return EMPTY
    return EMPTY


# ============================================================
# 真透视
# ============================================================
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


def cell_center_src(col, row):
    u = (col + 0.5) / MAP_COLS
    v = (row + 0.5) / MAP_ROWS
    return map_uv_to_src(u, v)


def build_map(img):
    global map_ready
    img_w = img.width()
    img_h = img.height()

    for row in range(MAP_ROWS):
        for col in range(MAP_COLS):
            sx, sy = cell_center_src(col, row)
            cx, cy = int(round(sx)), int(round(sy))
            votes = {EMPTY: 0, WALL: 0, BOX: 0, TARGET: 0, BOMB: 0}
            for dx in range(-2, 3):
                for dy in range(-2, 3):
                    px, py = cx + dx, cy + dy
                    if 0 <= px < img_w and 0 <= py < img_h:
                        l, a, b = get_pixel_lab(img, px, py)
                        cat = classify_pixel(l, a, b)
                        if cat in votes:
                            votes[cat] += 1
            if votes[BOX] >= 1 and votes[BOX] >= votes[TARGET]:
                game_map[row][col] = BOX
            elif votes[TARGET] >= 4 and votes[TARGET] > votes[WALL]:
                game_map[row][col] = TARGET
            elif votes[BOMB] >= 4 and votes[BOMB] > votes[WALL]:
                game_map[row][col] = BOMB
            else:
                game_map[row][col] = max(votes, key=votes.get)

    for col in range(MAP_COLS):
        game_map[0][col] = WALL
        game_map[MAP_ROWS - 1][col] = WALL
    for row in range(MAP_ROWS):
        game_map[row][0] = WALL
        game_map[row][MAP_COLS - 1] = WALL
    game_map[4][1] = EMPTY  # 5行2列强制空地 (0-index: row=4, col=1)
    map_ready = True


_MAP_CHAR = {
    EMPTY: '-',
    WALL: '#',
    BOX: '$',
    TARGET: '.',
    BOMB: '*',
}


def map_row_str(row):
    return "".join(_MAP_CHAR.get(game_map[row][c], '?') for c in range(MAP_COLS))


def map_to_str():
    return "\n".join(map_row_str(r) for r in range(MAP_ROWS))


def map_payload_192():
    parts = []
    for r in range(MAP_ROWS):
        parts.append(map_row_str(r))
    return "".join(parts)


# ============================================================
# 串口发送
# ============================================================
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


# ============================================================
# 调试绘制
# ============================================================
def draw_debug(img):
    corners = FIXED_CORNERS
    for i in range(4):
        x1, y1 = corners[i]
        x2, y2 = corners[(i + 1) % 4]
        img.draw_line(int(x1), int(y1), int(x2), int(y2), color=(0, 255, 0), thickness=2)
    for x, y in corners:
        img.draw_circle(int(x), int(y), 4, color=(255, 0, 0), thickness=1)
    # 左下角地图参数显示已移除


def poll_uart_cmd():
    global mode
    if not uart.any():
        return
    cmd = uart.read(1)
    print("cmd:", cmd)
    try:
        uart.write("@ACK\r\n")
    except:
        pass
    if cmd == CMD_SCAN:
        mode = 1
        print("Mode=1 SCAN")
    elif cmd == CMD_RESEND:
        mode = 2
        print("Mode=2 RESEND")
    else:
        print("unknown cmd, ignore")


# ============================================================
# 主循环
# ============================================================
print("[Camera1] map + UART(2,9600) @-protocol (no bomb)")
print("CMD 0x01=SCAN 0x02=RESEND")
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

    if DEBUG_AUTO_SCAN and frame_count > 0 and frame_count % 60 == 0 and mode == 0:
        build_map(img)
        print(map_to_str())

    if DEBUG_DRAW:
        draw_debug(img)
        img.draw_string(10, 10, status_text, color=(0, 255, 255), scale=1)
        img.draw_string(200, 10, "FPS:%.1f" % clock.fps(), color=(255, 255, 255), scale=1)

    frame_count += 1
