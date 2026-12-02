"""
camera1_map 格级校准版 - 每格保存 5 种元素的 LAB 参考值, 最近邻分类
解决 LED 屏幕中心亮边缘暗导致的固定阈值失效问题
"""
import sensor, image, time
from machine import UART

# OpenART/OpenMV MicroPython: 用 ubinascii 做 base64 解码
import ubinascii

def _b64decode(s):
    return ubinascii.a2b_base64(s)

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

MAP_ROWS, MAP_COLS = 12, 16
EMPTY, WALL, BOX, TARGET, EXPLOSION = 0, 1, 2, 3, 4
_EL = {0: '-', 1: '#', 2: '$', 3: '.', 4: '*'}

FIXED_CORNERS = [(34, 36), (260, 37), (260, 193), (34, 200)]

# ---- 格级校准数据 (base64, 2880 bytes → 3840 chars) ----
_CAL_B64 = (
"LXxsKrYmOWK0LcQ0JY6NMXtqK7MnP1m5McwyK5CQNX9jK7EnRFa/M9A0LJaPN4Rb"
"LKwpSFXFNdc5LqCOO4pTJcAeTFXLPOJELriXPI5NKLciUFPOPOJEMbqTPZBLJrwg"
"UVXPPOJENMeWPZNGJr4fUlbQPOJENcyWPZVFJr4fU1XRPOJENc2RPJJJJr8eUVXP"
"POJENs+UO5JHJcEdT1TNPOJEM8mUN49LJMQcTFXKPOJEL8OUM5FMI8YbSVbJOuFC"
"LcCaLY5VI8oaRFfFON4+KLicJYdhIssYPlzANdw4IqeiH4FuIcwXNmG5LtYvG5mc"
"MHtsKLgjPVy9L88vJpSROH1tJrogRFbBM880LJeUOIdVLaorSlXHNtY6L52WQH9i"
"KLYiTlLNOdo/MaiWQ35hKLcjVFHRPOBENbKfQoZYKLYjVlPUPOJEN8erQo5NKrIm"
"WlPXPOFEN8itR4RWK64oXFfZPOFEN8qwRodULK4pXFnZPOFENsuxRItQKrImXFfY"
"POFEN8qxQIhWKbMlWFXVPOJEN8uzPIdbKLoiVFXSPOJENsuxN4RgJcEdUFXOPOJE"
"McSuMYJoI8YbSlbKO+FDLL2nKYBrIssYQVrCMto0JK+kHYJuIssYN2G6LtYwHJiX"
"MXprKbclPlq9MM4xKJOSNnxtI8UbQ1fENNo4KqSZPH9nJMQbTFPLOt9BLq2cQX5i"
"Jr8eUk/QPOJEMrehQotNKrMmWFDVPOJEN8OvSIJZK7EnW1HYPOFEOMixS4JbLK0p"
"XmDbPOBEN8myR4ZVLawqX2fdPOBEN8m0TIBdLqosYGrdPOBFN8i5SIRXLK0pYGnd"
"POBEN8m4Q45PKrImXV7aPOFEN8q5P5NJKLgiWVXWPOJENsu6O5dCJsAeVFXSPOJE"
"Nsq4Mn5rI8YbTVbMPOJELr+uKn9sIsoZQ1vEON49JrOpH4hiIsoYOWG8MNgxHp2b"
"MXtrKbclPly7MdAxKJWSNn5lLLEpR1bENc84L5WWQX1nKrAlT1PNOdY+M6WZQ4lR"
"M5k1VlHTPd1FN6+dSINXL6YuW1DYPOBEO72mS4BbMKUvX2XdPd9FPL+qT31iL6gu"
"YWvdPd9FOMazSYJYL6guYWvdPd5FOMa3TIFdL6guYWvdPd5FOMe1R4VVLasqYWvd"
"PeBFN8i4R4NaLawqX2TdPOBEN8m6RIRbK7EnXFvZPOFENsq7P4NgKLgiV1jUPOJE"
"Nsu8N4BtJMQbT1jOPOJEMsO1LX5xI8oZRlnGOd8/KLWqJIhdI8YaO1+9MNcwIZ+b"
"MHtsLLIoPly4McozKo+OOXxwJ7wgRlbDNM43L5WRQX1nMKQvT1TNNdk4M6KVRIdT"
"NJc2WFDVPdtGOLKdTXxgLqcsXFPZPN9FPLyoS35cMKUwX2bdPd5FO76sTH9eLqgt"
"YWvdPd5FOMexR4VVL6guYWvdPd5FOMe2TX5eL6guYWvdPd9FOMe6RItPLasqYWvd"
"PeBFN8e7SYNZLawqX2fdPOBFN8i9R4RYK64oXF3ZPOFENsm9O5hCJ7ohV1jUPOJE"
"Nsu+OX9wJMIcUVnPPOJEM8O6L31vI8kaR1bHOeBAKbSqJolZJMIcPVy/MNYxI6Cc"
"L3xqLLAqLqQ1MMc2Ko6NMKgwKLgiRWprNMw3L5CQO4RdMKYwTlLJONE+Mp2TRIZT"
"NZc3V1LUPttHOK+dTH1dLagrXFHZPOBEO8CoSYNXMaMxX2TcPd5FPL6qTX9eLaor"
"YWvdPd9FOMezTn1fLqksYWvdPd9FN8a6TntgLqosYWvdPd9FN8e6TX9dLawqYWvd"
"PeBFN8e7S4FbLK0pX2bdPOBEN8e+RIZYK7EnXFrZPOFENsm+P4BiKLgiV1bUPOJE"
"Nsu+N35sJMMcUFjPPOJENMe8L3x0I8kaR1jHOuFBKbWqKIxVIsUaPF2+Mto0IqKe"
"LnxrLLEqLaE5L8U3KY6NQmdwJ7giNJVDNMk3L5CQM6E1K7AnTFbHOM8+M5qUQolQ"
"M500VVLTPdhFN6yYTHxiK68nW1HYPN5FPLynTXtgLawqXl3bPd9FPL2lTIBdLKwp"
"X2PcPOBFOMetTX1eLawqYGrdPeBFOMe1Tn1fLawqYWvdPd9FN8i3TX5fLawqYGnd"
"POBFN8i6S4FbLK4pXmHbPOBEN8i/P5RHKbUkWVbWPOFENsq+OphBJr4fVVTSPOJE"
"N8m/OIBqJMMcT1bOPOJEML+2MX1xI8gaR1fHOuFBKbapJYxWIscZO2C9M9o1IaOe"
"Ln1qLK8rO2GvL8I4KYyJNn1zJ7kiQlq6M8k1LY+LPH1tL6svS1XHN808KqR5Qntp"
"LqcsUlLPO9VCNaOXQ35gL6EvVlDUPOFENbmhRoBeKrEmWlLXPOFEOcGySINZK7En"
"XFbZPOFEOMesSn9bK7AnXl7bPOBEN8izS39bLK4pX2PcPOBEN8i4TIBdLK4pXmLc"
"POBEN8i7SIJaKrMmW1nYPOFEOdpAQIFfLqgtVlXUPOJEN8m8OZtCJrwgUlXQPOJE"
"M760NX5uJMQbTFXLPOJELbmuMH1xI8kZRVjFOd8/KLKmKYRgI8UbPF6+MdkzIqKb"
"LHxqK7ArOWOuLcE7J42KNHp3KLciQFq4M8k0LI+NOX1xKrEmSFfFNc44MJaQPn5q"
"MKYvRFurONQ+M5+VQH5mL6IuUlXQPOBENLCfPZNFKbMlVVPSPOJENryrRYJcLKwp"
"WVHVPOFEOcKqRoJbKrImWlTXPOFEOMaySX9fK7AnXFbZPOFEOMWwR39eK7AnW1PX"
"POFEOMazQYFfL6MuVlXUPOJEN8m7O4FjJsAeQmyUPOJEMsSzOX9qJb4eTlXNPOJE"
"LbZVM3xwJMMcSFfIOuFBKrGlL3xwJMIcQljDON49JqylKYBkJb4eO1++MNYxIpyZ"
"LH1pKqsxOGSvLLw9JouKL3pzKLYjO168L9EuJZWSNHtzKrYlOmKuM9E1LJiTOX5t"
"KrElSVXINtU6L56RO35pKbIkTFTLOt9BL6WePoxQJ7sgUFLOPOJEMbehPJhELqYs"
"VFHSPOBENbSjPpFIKbUkVVPSPOJENbuqPpJHKbQkVlPTPOJENsKwPJdDJr8fUlXQ"
"POJEM8SwOZdAJcEdT1TOPOJEML+tNI5OJMUbS1bLPOJELbmnL5hEI8cbR1fHOuFB"
"KbKlL3xwI8UaQlfDN949Jq2kKn1yI8QbPlvANNs3I6OfJ4FmJMIdOF+6K9AzH5iW"
"KntsKKg1NWWrKblAJYyJKnxzI8EeOGS6LNAwIpOQL3pyI8UaPlrAMdcxJZyYNHly"
"Jr0fQ1bEM9Y1K5qXNn1yJ7sgRlbGNtw7LKSbOIdaJMQcSVXJOuFBLK6gPH9pLakr"
"TFXMNNo4MaicO39mKrAmTVPMO+FDL66cOYBoKLUjTFXLPOJELbSkNn9rKrEmSVXJ"
"O+FDK7WlNH1tJ7giRlfGOd8/KbKmMntxJb4eQ1fEON4+J6+kLn1vJr0fP1nBNt07"
"JKmhK3txJMEdO16+M9o1IqGdJ3xzIsEfN2C6LtUwHZqZIn9vILgpM162JcU3G4+T"
"JX1vJKM+M2KrMHBvMW11J35tJbEuNWS1J8E7Io6LKn9oKbYlOmC5LMc2Jo+NLn1p"
"J7sgPVu/L9MvJZeTMHtqJ74gP1nBMtYzKJuYMntrJMQbQFrBNt07J6igMYBjJr0f"
"QljDNdw5KKSdM39mJ7ohQlfDNdw6KKabL4NfI8UbQljDON49J66hMH9kJcAdQVjC"
"Nt06JqmeLINfI8UaPlrANdw5JKehKYFjJMQbO16+M9o1IqOeJIFoI8UaN2C6L9cw"
"HpuZJINmI8IdNV+4Kc8zHJWWIIBuH7koMV+1JMY2GZCWHnx0HKg7LGCwHrdEF4uS"
)

_CAL_DATA = None  # 解码后: list of list of list of (elem,L,A,B)


def _load_cal():
    global _CAL_DATA
    raw = _b64decode(_CAL_B64)
    data = []
    p = 0
    for r in range(MAP_ROWS):
        row = []
        for c in range(MAP_COLS):
            refs = []
            # 校准数据存储顺序: WALL(1), EMPTY(0), BOX(2), TARGET(3), EXPLOSION(4)
            for eid in (WALL, EMPTY, BOX, TARGET, EXPLOSION):
                L = raw[p]
                A = raw[p + 1] - 128
                B = raw[p + 2] - 128
                refs.append((eid, L, A, B))
                p += 3
            row.append(refs)
        data.append(row)
    _CAL_DATA = data


def classify_cell(row, col, l, a, b):
    """最近邻: 与该格 5 种元素的参考 LAB 比对, 取距离最小的. A/B 权重×2"""
    refs = _CAL_DATA[row][col]
    best_e, best_d = EMPTY, 999999
    for eid, rl, ra, rb in refs:
        dl = l - rl
        da = a - ra
        db = b - rb
        d = dl * dl + (da * da + db * db) * 2
        if d < best_d:
            best_d = d
            best_e = eid
    return best_e


game_map = [[EMPTY] * MAP_COLS for _ in range(MAP_ROWS)]
map_ready = False


def get_pixel_lab(img, x, y):
    try:
        px = img.get_pixel(x, y)
        r, g, b = float(px[0]), float(px[1]), float(px[2])
        rn, gn, bn = r / 255.0, g / 255.0, b / 255.0
        rl = ((rn + 0.055) / 1.055) ** 2.4 if rn > 0.04045 else rn / 12.92
        gl = ((gn + 0.055) / 1.055) ** 2.4 if gn > 0.04045 else gn / 12.92
        bl = ((bn + 0.055) / 1.055) ** 2.4 if bn > 0.04045 else bn / 12.92
        xv = 1.0 / 0.95047 * (0.4124564 * rl + 0.3575761 * gl + 0.1804375 * bl)
        yv = 0.2126729 * rl + 0.7151522 * gl + 0.0721750 * bl
        zv = 1.0 / 1.08883 * (0.0193339 * rl + 0.1191920 * gl + 0.9503041 * bl)
        fy = yv ** (1.0 / 3.0) if yv > 0.008856 else 7.787 * yv + 16.0 / 116.0

        def _f(t):
            return t ** (1.0 / 3.0) if t > 0.008856 else 7.787 * t + 16.0 / 116.0

        L = max(0, min(100, int(116.0 * fy - 16.0)))
        A = max(-128, min(127, int(500.0 * (_f(xv) - fy))))
        B = max(-128, min(127, int(200.0 * (fy - _f(zv)))))
        return (L, A, B)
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
            votes = {EMPTY: 0, WALL: 0, BOX: 0, TARGET: 0, EXPLOSION: 0}
            # 3×3 窗口减边界混入; 取中心 9 点 + 外围 8 点共 17 点 (折中)
            for dx in range(-2, 3):
                for dy in range(-2, 3):
                    if abs(dx) <= 1 and abs(dy) <= 1:
                        w = 2  # 内层 3×3 加权 ×2
                    else:
                        w = 1  # 外层 1 圈 ×1
                    px, py = cx + dx, cy + dy
                    if 0 <= px < img_w and 0 <= py < img_h:
                        l, a, b = get_pixel_lab(img, px, py)
                        cat = classify_cell(row, col, l, a, b)
                        votes[cat] = votes.get(cat, 0) + w
            # 投票: 小众元素降低门槛 (5×5 加权后 ≈34 总票)
            if votes[EXPLOSION] >= 4 and votes[EXPLOSION] > votes[WALL]:
                game_map[row][col] = EXPLOSION
            elif votes[BOX] >= 2 and votes[BOX] >= votes[TARGET]:
                game_map[row][col] = BOX
            elif votes[TARGET] >= 4 and votes[TARGET] > votes[WALL]:
                game_map[row][col] = TARGET
            else:
                game_map[row][col] = max(votes, key=votes.get)
    for col in range(MAP_COLS):
        game_map[0][col] = WALL
        game_map[MAP_ROWS - 1][col] = WALL
    for row in range(MAP_ROWS):
        game_map[row][0] = WALL
        game_map[row][15] = WALL
    map_ready = True


def map_row_str(row):
    return "".join(_EL.get(game_map[row][c], '?') for c in range(MAP_COLS))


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


# 启动: 解码校准数据 + 自检
print("[Camera1] loading cal data...")
_load_cal()
print("[Camera1] cal data loaded, %d cells" % (MAP_ROWS * MAP_COLS))
# 自检: 打印 (0,0) 和 (6,8) 的参考值, 确认解码正确
r0c0 = _CAL_DATA[0][0]
r6c8 = _CAL_DATA[6][8]
print("[CAL-CHK] (0,0): " + str(r0c0))
print("[CAL-CHK] (6,8): " + str(r6c8))
# 预期 (0,0): [(1,48,-6,-15),(0,42,54,-90),(2,57,-30,52),(3,45,68,-76),(4,37,14,13)]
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
    img.draw_string(10, 225, "CALIB " + status_text, color=(0, 255, 255), scale=0.8)
    img.draw_string(230, 225, "FPS:%.1f" % clock.fps(), color=(255, 255, 255), scale=0.8)
    frame_count += 1
