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
    (35, 28),    # 左上 TL
    (261, 31),   # 右上 TR
    (259, 185),  # 右下 BR
    (37, 189),   # 左下 BL
]

# 外框跟踪参数：只在收到 SCAN 时使用，不占用每帧主循环
TRACK_SEARCH_RADIUS = 14     # 覆盖角点不超过 12 px 的偏移，额外留 2 px 余量
TRACK_EDGE_SAMPLES = 11      # 每条边均匀采样的扫描线数量
TRACK_EDGE_MARGIN = 0.12     # 跳过两端角部，避免相邻边干扰
TRACK_TANGENT_RADIUS = 2     # 每个扫描位置沿边线取 5 个像素投票
TRACK_WALL_RATIO_HIGH = 0.6  # 判定进入墙带
TRACK_WALL_RATIO_LOW = 0.4   # 判定处于外部背景
TRACK_MIN_EDGE_POINTS = 7    # 单边至少保留的有效扫描线数量
TRACK_OUTLIER_DISTANCE = 2.5 # 候选点到直线的最大距离（像素）
TRACK_MAX_LINE_RMS = 2.0     # 单边拟合最大均方根残差（像素）
TRACK_MAX_CORNER_SHIFT = 14  # 相对固定角点允许 12 px 偏移并留 2 px 拟合余量
TRACK_MIN_LENGTH_RATIO = 0.75
TRACK_MAX_LENGTH_RATIO = 1.30
TRACK_MIN_AREA_RATIO = 0.65
TRACK_MAX_AREA_RATIO = 1.45

current_corners = list(FIXED_CORNERS)
track_has_valid = False
track_status = "TRACK FIXED"
track_reason = "INIT"

# LAB 阈值 (效果不错的版本, 无炸弹)
THRESHOLD_YELLOW = (0, 100, -128, 0, 5, 127)
THRESHOLD_TARGET = (0, 100, 82, 127, -128, 127)
THRESHOLD_BOMB   = (24, 100, 15, 127, -44, 127)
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
def rgb_to_lab(r, g, b):
    """RGB(0-255) → LAB 转换"""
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


def get_pixel_lab(img, x, y):
    try:
        pixel = img.get_pixel(x, y)
        return rgb_to_lab(pixel[0], pixel[1], pixel[2])
    except:
        return (0, 0, 0)


def get_pixel_lab_sharp(img, x, y):
    """对角锐化采样: 3×3核 [1,0,1; 0,1,0; 1,0,1]/5 对RGB加权后转LAB"""
    try:
        r_sum, g_sum, b_sum, cnt = 0, 0, 0, 0
        for dx, dy in [(-1,-1), (1,-1), (0,0), (-1,1), (1,1)]:
            try:
                p = img.get_pixel(x + dx, y + dy)
                r_sum += p[0]
                g_sum += p[1]
                b_sum += p[2]
                cnt += 1
            except:
                pass
        if cnt == 0:
            return (0, 0, 0)
        return rgb_to_lab(r_sum // cnt, g_sum // cnt, b_sum // cnt)
    except:
        return (0, 0, 0)


SHARPEN = False  # 是否启用对角锐化（True=对角均值模糊，非真锐化；分类已够好则关闭）


def sample_lab(img, x, y):
    """根据SHARPEN开关选择采样方式"""
    if SHARPEN:
        return get_pixel_lab_sharp(img, x, y)
    return get_pixel_lab(img, x, y)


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
    # 炸弹: LAB阈值 (L24-100, A15-127, B-44~127)
    if _in_thr(l, a, b, THRESHOLD_BOMB):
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


# 透视系数（自动对齐后更新）
_A, _B, _C, _D, _E, _F, _G, _H = compute_perspective_coeffs(current_corners)


def update_perspective(corners):
    global _A, _B, _C, _D, _E, _F, _G, _H
    _A, _B, _C, _D, _E, _F, _G, _H = compute_perspective_coeffs(corners)


def map_uv_to_src(u, v):
    den = _G * u + _H * v + 1.0
    if abs(den) < 1e-9:
        den = 1e-9
    return (_A * u + _B * v + _C) / den, (_D * u + _E * v + _F) / den


def cell_center_src(col, row):
    u = (col + 0.5) / MAP_COLS
    v = (row + 0.5) / MAP_ROWS
    return map_uv_to_src(u, v)


# ============================================================
# 外框跟踪：沿固定四边的法线寻找墙带外边缘
# ============================================================
def _wall_ratio_at(img, x, y, tx, ty):
    """沿边线方向取 5 点投票，返回当前位置属于墙色的比例。"""
    wall_count = 0
    total = 0
    for k in range(-TRACK_TANGENT_RADIUS, TRACK_TANGENT_RADIUS + 1):
        sx = int(round(x + tx * k))
        sy = int(round(y + ty * k))
        if 0 <= sx < img.width() and 0 <= sy < img.height():
            l, a, b = sample_lab(img, sx, sy)
            if _in_thr(l, a, b, THRESHOLD_WALL):
                wall_count += 1
            total += 1
    if total == 0:
        return 0.0
    return wall_count / total


def find_nearest_wall_outer(img, base_x, base_y, nx, ny, tx, ty):
    """从外侧沿内法线扫描，只保留离固定边最近的墙带外边缘。"""
    best_point = None
    best_distance = TRACK_SEARCH_RADIUS + 1
    prev_ratio = 0.0
    for offset in range(-TRACK_SEARCH_RADIUS, TRACK_SEARCH_RADIUS + 1):
        x = base_x + nx * offset
        y = base_y + ny * offset
        ratio = _wall_ratio_at(img, x, y, tx, ty)
        if prev_ratio <= TRACK_WALL_RATIO_LOW and ratio >= TRACK_WALL_RATIO_HIGH:
            distance = abs(offset)
            if distance < best_distance:
                best_point = (x, y)
                best_distance = distance
        prev_ratio = ratio
    return best_point


def collect_edge_points(img, corners, edge_index):
    """收集一条边各扫描线上离固定边最近的外边缘点。"""
    p0 = corners[edge_index]
    p1 = corners[(edge_index + 1) % 4]
    vx = float(p1[0] - p0[0])
    vy = float(p1[1] - p0[1])
    length = (vx * vx + vy * vy) ** 0.5
    if length < 1.0:
        return []

    tx = vx / length
    ty = vy / length
    # TL→TR→BR→BL 为顺时针顺序，右法线指向四边形内部
    nx = -ty
    ny = tx

    points = []
    span = 1.0 - 2.0 * TRACK_EDGE_MARGIN
    for i in range(TRACK_EDGE_SAMPLES):
        if TRACK_EDGE_SAMPLES > 1:
            ratio = TRACK_EDGE_MARGIN + span * i / (TRACK_EDGE_SAMPLES - 1)
        else:
            ratio = 0.5
        base_x = p0[0] + vx * ratio
        base_y = p0[1] + vy * ratio
        point = find_nearest_wall_outer(img, base_x, base_y, nx, ny, tx, ty)
        if point is not None:
            points.append(point)
    return points


def _fit_axis_line(points, dependent_axis):
    """最小二乘拟合 y=ax+b 或 x=ay+b，并返回直线与各点残差。"""
    count = len(points)
    if count < 2:
        return None, []

    if dependent_axis == 1:
        independent = [float(p[0]) for p in points]
        dependent = [float(p[1]) for p in points]
    else:
        independent = [float(p[1]) for p in points]
        dependent = [float(p[0]) for p in points]

    mean_i = sum(independent) / count
    mean_d = sum(dependent) / count
    denominator = 0.0
    numerator = 0.0
    for i in range(count):
        di = independent[i] - mean_i
        denominator += di * di
        numerator += di * (dependent[i] - mean_d)
    if denominator < 1e-6:
        return None, []

    slope = numerator / denominator
    intercept = mean_d - slope * mean_i
    residuals = []
    scale = (1.0 + slope * slope) ** 0.5
    for i in range(count):
        residuals.append(abs(dependent[i] - (slope * independent[i] + intercept)) / scale)
    return (slope, intercept), residuals


def fit_edge_line(points, edge_index):
    """剔除扫描点中的离群点后拟合一条外框直线。"""
    if len(points) < TRACK_MIN_EDGE_POINTS:
        return None
    dependent_axis = 1 if edge_index in (0, 2) else 0
    line, residuals = _fit_axis_line(points, dependent_axis)
    if line is None:
        return None

    filtered = []
    for point, residual in zip(points, residuals):
        if residual <= TRACK_OUTLIER_DISTANCE:
            filtered.append(point)
    if len(filtered) < TRACK_MIN_EDGE_POINTS:
        return None

    line, residuals = _fit_axis_line(filtered, dependent_axis)
    if line is None:
        return None
    rms = (sum(r * r for r in residuals) / len(residuals)) ** 0.5
    if rms > TRACK_MAX_LINE_RMS:
        return None
    return (line, rms, len(filtered))


def intersect_edge_lines(horizontal, vertical):
    """求 y=ax+b 与 x=cy+d 的交点；近平行时返回 None。"""
    a, b = horizontal
    c, d = vertical
    denominator = 1.0 - a * c
    if abs(denominator) < 1e-6:
        return None
    x = (c * b + d) / denominator
    y = a * x + b
    return (x, y)


def _point_distance(p0, p1):
    dx = float(p1[0] - p0[0])
    dy = float(p1[1] - p0[1])
    return (dx * dx + dy * dy) ** 0.5


def _quad_area(corners):
    area = 0.0
    for i in range(4):
        x0, y0 = corners[i]
        x1, y1 = corners[(i + 1) % 4]
        area += x0 * y1 - x1 * y0
    return abs(area) * 0.5


def validate_tracked_corners(corners, previous, img_w, img_h):
    """检查四角顺序、跳变、边长、面积及画面范围。"""
    if len(corners) != 4:
        return False, "COUNT"

    for point in corners:
        if point is None:
            return False, "INTERSECT"
        if point[0] < 0 or point[1] < 0 or point[0] >= img_w or point[1] >= img_h:
            return False, "BOUNDS"

    cross_sign = 0
    for i in range(4):
        p0 = corners[i]
        p1 = corners[(i + 1) % 4]
        p2 = corners[(i + 2) % 4]
        cross = ((p1[0] - p0[0]) * (p2[1] - p1[1]) -
                 (p1[1] - p0[1]) * (p2[0] - p1[0]))
        if abs(cross) < 1e-6:
            return False, "FLAT"
        sign = 1 if cross > 0 else -1
        if cross_sign == 0:
            cross_sign = sign
        elif sign != cross_sign:
            return False, "NONCONVEX"

    for current, old in zip(corners, previous):
        if _point_distance(current, old) > TRACK_MAX_CORNER_SHIFT:
            return False, "SHIFT"

    for i in range(4):
        new_length = _point_distance(corners[i], corners[(i + 1) % 4])
        old_length = _point_distance(previous[i], previous[(i + 1) % 4])
        if old_length < 1.0:
            return False, "OLD_LENGTH"
        ratio = new_length / old_length
        if ratio < TRACK_MIN_LENGTH_RATIO or ratio > TRACK_MAX_LENGTH_RATIO:
            return False, "LENGTH"

    old_area = _quad_area(previous)
    if old_area < 1.0:
        return False, "OLD_AREA"
    area_ratio = _quad_area(corners) / old_area
    if area_ratio < TRACK_MIN_AREA_RATIO or area_ratio > TRACK_MAX_AREA_RATIO:
        return False, "AREA"
    return True, "OK"


def track_board_corners(img, previous):
    """采集并拟合四条外框边，成功时返回新四角，失败保持调用方状态不变。"""
    fitted = []
    for edge_index in range(4):
        points = collect_edge_points(img, previous, edge_index)
        result = fit_edge_line(points, edge_index)
        if result is None:
            return None, "EDGE%d" % edge_index
        fitted.append(result[0])

    top, right, bottom, left = fitted
    corners = [
        intersect_edge_lines(top, left),
        intersect_edge_lines(top, right),
        intersect_edge_lines(bottom, right),
        intersect_edge_lines(bottom, left),
    ]
    valid, reason = validate_tracked_corners(corners, previous, img.width(), img.height())
    if not valid:
        return None, reason
    rounded = [(int(round(p[0])), int(round(p[1]))) for p in corners]
    return rounded, "OK"


def update_tracked_corners(img):
    """跟踪成功才更新四角；失败时保持最近一次有效结果或固定四角。"""
    global current_corners, track_has_valid, track_status, track_reason
    # 搜索和门控始终以固定标定为基准，避免连续扫描累积漂移
    new_corners, reason = track_board_corners(img, FIXED_CORNERS)
    track_reason = reason
    if new_corners is not None:
        current_corners = new_corners
        track_has_valid = True
        track_status = "TRACK OK"
        update_perspective(current_corners)
        print("[TRACK] OK", current_corners)
        return True

    track_status = "TRACK HOLD" if track_has_valid else "TRACK FIXED"
    print("[TRACK]", track_status, reason, current_corners)
    return False


def build_map(img):
    global map_ready
    img_w = img.width()
    img_h = img.height()

    update_tracked_corners(img)

    for row in range(MAP_ROWS):
        for col in range(MAP_COLS):
            sx, sy = cell_center_src(col, row)
            cx, cy = int(round(sx)), int(round(sy))
            votes = {EMPTY: 0, WALL: 0, BOX: 0, TARGET: 0, BOMB: 0}
            for dx in range(-2, 3):
                for dy in range(-2, 3):
                    px, py = cx + dx, cy + dy
                    if 0 <= px < img_w and 0 <= py < img_h:
                        l, a, b = sample_lab(img, px, py)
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
    corners = current_corners
    # 参考四角（黄色虚线）
    for i in range(4):
        x1, y1 = FIXED_CORNERS[i]
        x2, y2 = FIXED_CORNERS[(i + 1) % 4]
        img.draw_line(int(x1), int(y1), int(x2), int(y2), color=(255, 255, 0), thickness=1)
    # 对齐后四角（绿色实线）
    for i in range(4):
        x1, y1 = corners[i]
        x2, y2 = corners[(i + 1) % 4]
        img.draw_line(int(x1), int(y1), int(x2), int(y2), color=(0, 255, 0), thickness=2)
    for x, y in corners:
        img.draw_circle(int(x), int(y), 4, color=(255, 0, 0), thickness=1)
    color = (0, 255, 0) if track_status == "TRACK OK" else (255, 128, 0)
    img.draw_string(10, 22, track_status, color=color, scale=1)
    if track_status != "TRACK OK":
        img.draw_string(10, 34, track_reason, color=color, scale=1)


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
