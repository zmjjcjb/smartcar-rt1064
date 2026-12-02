"""
摄像头2 - 图案识别 (第一视角)
功能: TFLite 双模型分类 → 卡通(A~J) / 数字(0~9)
安装: 车顶，对准屏幕右半边 (第一视角)
通信: UART2 9600 → RT1064 UART4 (C16/C17)

协议 (与 vision_identify.c 对齐):
  RT1064 → CAM: 1 字节
    0x01  卡通识别 → @A~@J
    0x02  数字识别 → @0~@9
  CAM → RT1064: @X\r\n (X = 单字符)
"""
import sensor, image, time
from machine import UART
import tf

# ============================================================
# 摄像头初始化
# ============================================================
sensor.reset()
sensor.set_pixformat(sensor.RGB565)
sensor.set_framesize(sensor.QVGA)
sensor.set_brightness(880)

sensor.set_auto_gain(False)
sensor.set_auto_whitebal(False)
sensor.set_gainceiling(16)
sensor.set_framerate(60)
sensor.skip_frames(time=20)
sensor.set_vflip(1)
sensor.skip_frames(time=200)
sensor.set_hmirror(1)

sensor.skip_frames(time=200)
clock = time.clock()

# UART: 9600 → RT1064
uart = UART(2, 9600)

# ============================================================
# 模型加载 (双模型)
# ============================================================

# 卡通模型
try:
    net_cartoon = tf.load("/sd/cartoon7600_4.tflite", load_to_fb=True)
    print("[Camera2] Cartoon model loaded")
except Exception as e:
    net_cartoon = None
    print("[Camera2] Cartoon model load FAIL:", e)

# 数字模型
try:
    net_number = tf.load("/sd/number6000_compress.tflite", load_to_fb=True)
    print("[Camera2] Number model loaded")
except Exception as e:
    net_number = None
    print("[Camera2] Number model FAIL:", e)
    # 尝试回退到 num1.tflite
    try:
        net_number = tf.load("/sd/num1.tflite", load_to_fb=True)
        print("[Camera2] Number model (fallback) loaded")
    except Exception as e2:
        net_number = None
        print("[Camera2] Number model fallback also FAIL:", e2)

# ============================================================
# 标签 (硬编码, 无需 SD 卡 .txt 文件)
# ============================================================

# 卡通标签 0~9 → 类名 (与模型输出顺序一致)
CARTOON_LABELS = [
    "00mickey_mouse",
    "01pikachu",
    "02spongebob_squarepants",
    "03pleasant_sheep",
    "04donald_duck",
    "05nezha",
    "06big_head_son",
    "07gg_bond",
    "08calabash_brothers",
    "09grey_wolf",
]

# 数字标签 0~9 → 数字字符
NUMBER_LABELS = ["0", "1", "2", "3", "4", "5", "6", "7", "8", "9"]

# 卡通类名 → 字母 A~J
CARTOON_TO_LETTER = {
    "00mickey_mouse":           "A",
    "01pikachu":                "B",
    "02spongebob_squarepants":  "C",
    "03pleasant_sheep":         "D",
    "04donald_duck":            "E",
    "05nezha":                  "F",
    "06big_head_son":           "G",
    "07gg_bond":                "H",
    "08calabash_brothers":      "I",
    "09grey_wolf":              "J",
}

# 识别 ROI (固定区域)
ROI = (37, 37, 260, 190)

# 模式: 0=空闲 1=卡通 2=数字
mode = 0

# 滑动窗口结果缓冲 (各函数独立)
buf_cartoon = [['', 0.0] for _ in range(5)]
buf_number = [['', 0.0] for _ in range(5)]
idx_cartoon = 0
idx_number = 0


# ============================================================
# 卡通识别
# ============================================================
def recognition_cartoon(img):
    global idx_cartoon
    for obj in tf.classify(net_cartoon, img, roi=ROI, min_scale=1.0, scale_mul=0.5):
        lst = sorted(zip(CARTOON_LABELS, obj.output()),
                     key=lambda x: x[1], reverse=True)
        res, score = lst[0]
        buf_cartoon[idx_cartoon] = [res, score]
        idx_cartoon = (idx_cartoon + 1) % 5

        # 5 帧窗口取最优
        if idx_cartoon == 0:
            best = max(buf_cartoon, key=lambda x: x[1])
            if best[1] > 0.7:
                return best[0]

        # 高置信度直接返回
        if score > 0.85:
            idx_cartoon = 0
            return res
    return None


# ============================================================
# 数字识别
# ============================================================
def recognition_number(img):
    global idx_number
    for obj in tf.classify(net_number, img, roi=ROI, min_scale=1.0, scale_mul=0.5):
        lst = sorted(zip(NUMBER_LABELS, obj.output()),
                     key=lambda x: x[1], reverse=True)
        res, score = lst[0]
        buf_number[idx_number] = [res, score]
        idx_number = (idx_number + 1) % 5

        if idx_number == 0:
            best = max(buf_number, key=lambda x: x[1])
            if best[1] > 0.7:
                return best[0]

        if score > 0.80:
            idx_number = 0
            return res
    return None


# ============================================================
# 主循环
# ============================================================
print("[Camera2] Pattern detector ready, UART2 9600")

while True:
    clock.tick()
    img = sensor.snapshot()

    # 1. 轮询 UART 二进制命令
    if uart.any():
        cmd = uart.read(1)
        if cmd == b'\x01':
            mode = 1
            print("[Camera2] CMD: CARTOON")
        elif cmd == b'\x02':
            mode = 2
            print("[Camera2] CMD: DIGIT")

    # 2. 卡通识别 → @A~@J
    if mode == 1:
        if net_cartoon is None:
            uart.write("@?\r\n")
        else:
            res = recognition_cartoon(img)
            if res:
                ch = CARTOON_TO_LETTER.get(res, "?")
                print("[Camera2] cartoon: %s → @%s" % (res, ch))
                uart.write("@%s\r\n" % ch)
            else:
                uart.write("@?\r\n")
        mode = 0

    # 3. 数字识别 → @0~@9
    if mode == 2:
        if net_number is None:
            uart.write("@?\r\n")
        else:
            res = recognition_number(img)
            if res:
                print("[Camera2] number: %s" % res)
                uart.write("@%s\r\n" % res)
            else:
                uart.write("@?\r\n")
        mode = 0

    # 4. 调试显示
    status = {0: "IDLE", 1: "CARTOON", 2: "NUMBER"}.get(mode, "?")
    img.draw_string(10, 10, "PAT2 FPS:%.1f %s" % (clock.fps(), status),
                    color=(255, 255, 255), scale=1.5)
