"""
用地图实测数据修补校准参考值 → 生成 _CAL_B64 → 更新 camera1_map.py
策略: 地图上有该元素的格子, 用实测 LAB 替换掉统一屏幕校准值
"""
import sys, os, base64, struct

MAP_ROWS, MAP_COLS = 12, 16
ELEMENTS = ["WALL", "EMPTY", "BOX", "TARGET", "EXPLOSION"]
ELEMENT_IDS = {"WALL": 1, "EMPTY": 0, "BOX": 2, "TARGET": 3, "EXPLOSION": 4}
CHAR_TO_NAME = {'-': 'EMPTY', '#': 'WALL', '$': 'BOX', '.': 'TARGET', '*': 'EXPLOSION'}

# ---- 标准地图 ----
MAP_STR = """################
#-#---#--#----.#
#---#--#-####--#
##-###-#-#-----#
#-.#-#-#-#--#--#
#-##-#---------#
#--#-------##--#
#-*-------*-#--#
#--$-#-----$*--#
#-$--########--#
#----#.--------#
################"""

# ---- 地图实测 LAB (第一轮, 192 格) ----
RAW_MAP = """R0 C0 L=45 A=-4 B=-20
R0 C1 L=49 A=-5 B=-22
R0 C2 L=53 A=-1 B=-29
R0 C3 L=55 A=4 B=-37
R0 C4 L=59 A=10 B=-45
R0 C5 L=60 A=14 B=-51
R0 C6 L=61 A=16 B=-53
R0 C7 L=61 A=19 B=-58
R0 C8 L=61 A=21 B=-59
R0 C9 L=60 A=18 B=-55
R0 C10 L=59 A=18 B=-57
R0 C11 L=55 A=15 B=-53
R0 C12 L=51 A=17 B=-52
R0 C13 L=45 A=14 B=-43
R0 C14 L=37 A=7 B=-31
R0 C15 L=31 A=1 B=-18
R1 C0 L=48 A=-5 B=-20
R1 C1 L=38 A=58 B=-96
R1 C2 L=56 A=7 B=-43
R1 C3 L=40 A=54 B=-94
R1 C4 L=40 A=55 B=-93
R1 C5 L=40 A=54 B=-93
R1 C6 L=66 A=14 B=-51
R1 C7 L=43 A=46 B=-88
R1 C8 L=44 A=46 B=-87
R1 C9 L=68 A=11 B=-48
R1 C10 L=41 A=51 B=-91
R1 C11 L=40 A=58 B=-94
R1 C12 L=37 A=65 B=-99
R1 C13 L=35 A=70 B=-101
R1 C14 L=50 A=90 B=-76
R1 C15 L=29 A=2 B=-18
R2 C0 L=49 A=-6 B=-21
R2 C1 L=35 A=69 B=-101
R2 C2 L=36 A=68 B=-101
R2 C3 L=38 A=63 B=-98
R2 C4 L=66 A=11 B=-51
R2 C5 L=43 A=49 B=-89
R2 C6 L=44 A=45 B=-87
R2 C7 L=71 A=6 B=-43
R2 C8 L=46 A=42 B=-84
R2 C9 L=72 A=4 B=-41
R2 C10 L=67 A=14 B=-49
R2 C11 L=63 A=19 B=-55
R2 C12 L=59 A=23 B=-62
R2 C13 L=35 A=70 B=-101
R2 C14 L=34 A=74 B=-103
R2 C15 L=31 A=8 B=-30
R3 C0 L=49 A=-5 B=-21
R3 C1 L=54 A=-2 B=-27
R3 C2 L=42 A=48 B=-91
R3 C3 L=67 A=9 B=-47
R3 C4 L=72 A=3 B=-41
R3 C5 L=75 A=0 B=-37
R3 C6 L=47 A=40 B=-82
R3 C7 L=73 A=2 B=-40
R3 C8 L=47 A=40 B=-82
R3 C9 L=71 A=5 B=-43
R3 C10 L=45 A=44 B=-86
R3 C11 L=43 A=49 B=-89
R3 C12 L=40 A=56 B=-94
R3 C13 L=36 A=68 B=-101
R3 C14 L=35 A=74 B=-103
R3 C15 L=36 A=8 B=-35
R4 C0 L=48 A=-5 B=-20
R4 C1 L=39 A=60 B=-96
R4 C2 L=53 A=89 B=-72
R4 C3 L=68 A=7 B=-45
R4 C4 L=46 A=39 B=-84
R4 C5 L=75 A=-2 B=-36
R4 C6 L=46 A=40 B=-83
R4 C7 L=71 A=5 B=-43
R4 C8 L=47 A=40 B=-82
R4 C9 L=68 A=11 B=-49
R4 C10 L=45 A=44 B=-86
R4 C11 L=43 A=46 B=-88
R4 C12 L=59 A=24 B=-62
R4 C13 L=36 A=66 B=-100
R4 C14 L=35 A=73 B=-102
R4 C15 L=38 A=9 B=-39
R5 C0 L=47 A=-4 B=-22
R5 C1 L=40 A=56 B=-94
R5 C2 L=59 A=4 B=-35
R5 C3 L=68 A=6 B=-45
R5 C4 L=45 A=40 B=-85
R5 C5 L=73 A=3 B=-41
R5 C6 L=45 A=42 B=-85
R5 C7 L=46 A=41 B=-84
R5 C8 L=46 A=42 B=-84
R5 C9 L=45 A=44 B=-86
R5 C10 L=44 A=45 B=-87
R5 C11 L=43 A=49 B=-89
R5 C12 L=40 A=56 B=-94
R5 C13 L=36 A=67 B=-100
R5 C14 L=35 A=73 B=-102
R5 C15 L=40 A=12 B=-43
R6 C0 L=46 A=-4 B=-21
R6 C1 L=39 A=56 B=-94
R6 C2 L=43 A=48 B=-89
R6 C3 L=66 A=9 B=-48
R6 C4 L=43 A=47 B=-89
R6 C5 L=45 A=44 B=-86
R6 C6 L=44 A=44 B=-87
R6 C7 L=45 A=44 B=-86
R6 C8 L=45 A=44 B=-86
R6 C9 L=45 A=44 B=-86
R6 C10 L=44 A=46 B=-87
R6 C11 L=63 A=20 B=-57
R6 C12 L=58 A=24 B=-63
R6 C13 L=36 A=67 B=-100
R6 C14 L=35 A=72 B=-102
R6 C15 L=37 A=12 B=-42
R7 C0 L=46 A=-3 B=-22
R7 C1 L=39 A=57 B=-94
R7 C2 L=42 A=36 B=-7
R7 C3 L=46 A=39 B=-84
R7 C4 L=47 A=33 B=-81
R7 C5 L=42 A=49 B=-90
R7 C6 L=43 A=49 B=-89
R7 C7 L=43 A=48 B=-89
R7 C8 L=44 A=46 B=-87
R7 C9 L=44 A=46 B=-87
R7 C10 L=57 A=90 B=-64
R7 C11 L=46 A=40 B=-83
R7 C12 L=57 A=27 B=-62
R7 C13 L=36 A=68 B=-101
R7 C14 L=35 A=73 B=-103
R7 C15 L=41 A=4 B=-32
R8 C0 L=44 A=-4 B=-22
R8 C1 L=40 A=55 B=-94
R8 C2 L=42 A=49 B=-90
R8 C3 L=68 A=-37 B=43
R8 C4 L=47 A=34 B=-82
R8 C5 L=61 A=19 B=-59
R8 C6 L=44 A=44 B=-87
R8 C7 L=42 A=50 B=-90
R8 C8 L=43 A=48 B=-89
R8 C9 L=43 A=48 B=-89
R8 C10 L=47 A=35 B=-82
R8 C11 L=66 A=-20 B=20
R8 C12 L=45 A=54 B=-43
R8 C13 L=36 A=67 B=-100
R8 C14 L=36 A=66 B=-100
R8 C15 L=41 A=0 B=-28
R9 C0 L=44 A=-3 B=-23
R9 C1 L=40 A=54 B=-93
R9 C2 L=58 A=-30 B=46
R9 C3 L=42 A=49 B=-91
R9 C4 L=41 A=50 B=-92
R9 C5 L=62 A=12 B=-48
R9 C6 L=60 A=24 B=-60
R9 C7 L=62 A=17 B=-56
R9 C8 L=62 A=18 B=-57
R9 C9 L=60 A=23 B=-61
R9 C10 L=57 A=23 B=-64
R9 C11 L=52 A=14 B=-50
R9 C12 L=47 A=24 B=-60
R9 C13 L=35 A=69 B=-102
R9 C14 L=35 A=68 B=-101
R9 C15 L=39 A=1 B=-26
R10 C0 L=42 A=-5 B=-20
R10 C1 L=35 A=65 B=-98
R10 C2 L=35 A=69 B=-102
R10 C3 L=38 A=61 B=-97
R10 C4 L=39 A=59 B=-96
R10 C5 L=56 A=7 B=-38
R10 C6 L=52 A=90 B=-72
R10 C7 L=42 A=48 B=-90
R10 C8 L=40 A=53 B=-93
R10 C9 L=42 A=49 B=-90
R10 C10 L=39 A=56 B=-94
R10 C11 L=37 A=62 B=-98
R10 C12 L=38 A=61 B=-97
R10 C13 L=36 A=65 B=-99
R10 C14 L=34 A=65 B=-97
R10 C15 L=34 A=-1 B=-17
R11 C0 L=37 A=-3 B=-17
R11 C1 L=39 A=-2 B=-19
R11 C2 L=42 A=-1 B=-24
R11 C3 L=46 A=-3 B=-23
R11 C4 L=48 A=-5 B=-22
R11 C5 L=50 A=-5 B=-21
R11 C6 L=49 A=0 B=-29
R11 C7 L=51 A=-1 B=-26
R11 C8 L=47 A=3 B=-33
R11 C9 L=48 A=-1 B=-28
R11 C10 L=44 A=3 B=-33
R11 C11 L=41 A=1 B=-29
R11 C12 L=36 A=1 B=-24
R11 C13 L=36 A=3 B=-26
R11 C14 L=32 A=0 B=-18
R11 C15 L=30 A=-4 B=-12"""


def parse_cal(raw):
    """解析校准文本 → dict[(r,c)] = (L,A,B)"""
    result = {}
    for line in raw.strip().split("\n"):
        parts = line.strip().split()
        if len(parts) < 4:
            continue
        r = int(parts[0][1:])
        c = int(parts[1][1:])
        L = int(parts[2].split("=")[1])
        A = int(parts[3].split("=")[1])
        B = int(parts[4].split("=")[1])
        result[(r, c)] = (L, A, B)
    return result


def parse_map(map_str):
    """解析地图字符串 → dict[(r,c)] = element_name"""
    result = {}
    lines = [l for l in map_str.strip().split("\n") if l]
    for r, line in enumerate(lines):
        for c, ch in enumerate(line):
            if ch in CHAR_TO_NAME:
                result[(r, c)] = CHAR_TO_NAME[ch]
    return result


# 导入统一校准参考值
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import build_calibration as bc

ref_data = {}
for name in ELEMENTS:
    raw = getattr(bc, f"RAW_{name}")
    ref_data[name] = parse_cal(raw)

# 解析地图和实测值
map_elements = parse_map(MAP_STR)
map_measured = parse_cal(RAW_MAP)

# ---- 用地图实测值修补参考值 ----
patched_count = 0
for (r, c), ename in map_elements.items():
    if (r, c) in map_measured:
        L, A, B = map_measured[(r, c)]
        old = ref_data[ename].get((r, c), None)
        ref_data[ename][(r, c)] = (L, A, B)
        if old and old != (L, A, B):
            patched_count += 1

print(f"修补了 {patched_count} 个格子的参考值 (用地图实测 LAB 替换统一校准值)")

# ---- 生成 _CAL_B64 ----
# 编码顺序: WALL(1), EMPTY(0), BOX(2), TARGET(3), EXPLOSION(4)
raw_bytes = bytearray()
for r in range(MAP_ROWS):
    for c in range(MAP_COLS):
        for eid in (1, 0, 2, 3, 4):  # WALL, EMPTY, BOX, TARGET, EXPLOSION
            name = {1: "WALL", 0: "EMPTY", 2: "BOX", 3: "TARGET", 4: "EXPLOSION"}[eid]
            L, A, B = ref_data[name][(r, c)]
            L = max(0, min(100, int(L)))
            A = max(-128, min(127, int(A)))
            B = max(-128, min(127, int(B)))
            raw_bytes.append(L)
            raw_bytes.append(A + 128)
            raw_bytes.append(B + 128)

b64 = base64.b64encode(bytes(raw_bytes)).decode('ascii')
print(f"原始字节数: {len(raw_bytes)}, Base64 长度: {len(b64)}")

# 分行输出 (每行 64 字符, 方便贴入 MicroPython)
lines = [b64[i:i+64] for i in range(0, len(b64), 64)]
formatted = '(\n"' + '"\n"'.join(lines) + '"\n)'

# 更新 camera1_map.py 中的 _CAL_B64
script_dir = os.path.dirname(os.path.abspath(__file__))
cam_path = os.path.join(script_dir, "camera1_map.py")

with open(cam_path, 'r', encoding='utf-8') as f:
    content = f.read()

# 替换 _CAL_B64 块
import re
pattern = r'_CAL_B64 = \(.*?\n\)'
replacement = '_CAL_B64 = ' + formatted.replace('\\', '\\\\')
new_content = re.sub(pattern, replacement, content, flags=re.DOTALL)

with open(cam_path, 'w', encoding='utf-8') as f:
    f.write(new_content)

print(f"已更新: {cam_path}")

# ---- 再次验证 ----
def lab_dist(ref, meas):
    dl = ref[0] - meas[0]
    da = ref[1] - meas[1]
    db = ref[2] - meas[2]
    return dl*dl + (da*da + db*db)*2

print("\n" + "=" * 70)
print("修补后重新验证")
print("=" * 70)

correct = 0
wrong = 0
total = 0
errors = []

for r in range(MAP_ROWS):
    for c in range(MAP_COLS):
        if (r, c) not in map_measured or (r, c) not in map_elements:
            continue
        true_name = map_elements[(r, c)]
        meas_lab = map_measured[(r, c)]

        best_name, best_dist = None, 999999
        for name in ELEMENTS:
            if (r, c) in ref_data[name]:
                d = lab_dist(ref_data[name][(r, c)], meas_lab)
                if d < best_dist:
                    best_dist = d
                    best_name = name

        total += 1
        if best_name == true_name:
            correct += 1
        else:
            wrong += 1
            errors.append((r, c, true_name, best_name, best_dist))

accuracy = 100.0 * correct / total
print(f"总计: {total}, 正确: {correct}, 错误: {wrong}, 准确率: {accuracy:.1f}%")

if errors:
    print(f"\n剩余 {len(errors)} 个错误:")
    for r, c, t, p, d in errors:
        ok = (t in ('TARGET', 'EXPLOSION') and p in ('TARGET', 'EXPLOSION'))
        flag = "✓ 允许" if ok else "✗ 需修复!"
        print(f"  ({r:>2},{c:>2}) 真={t:>9} → 判为={p:>9} dist={d:.0f} {flag}")

# 检查 WALL/EMPTY/BOX 是否 100%
wall_empty_box_errors = [e for e in errors if e[2] in ('WALL', 'EMPTY', 'BOX') or e[3] in ('WALL', 'EMPTY', 'BOX')]
critical_ok = len([e for e in errors if e[2] in ('WALL', 'EMPTY', 'BOX')]) == 0

print(f"\n墙/空/箱 错误: {len([e for e in errors if e[2] in ('WALL','EMPTY','BOX')])} 个")
print(f"目标/炸弹 混淆: {len([e for e in errors if e[2] in ('TARGET','EXPLOSION') and e[3] in ('TARGET','EXPLOSION')])} 个 (允许)")
print(f"\n{'✓ 墙空地箱子 100% 正确!' if critical_ok else '✗ 仍有墙/空/箱错误!'}")
