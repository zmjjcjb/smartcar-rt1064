import sensor,time, tf
from machine import UART

# ==================== 摄像头初始化 ====================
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

# ==================== LCD & 串口 ====================
'''lcd = seekfree.LCD180(1)
lcd.full()'''
uart = UART(2, 9600)  # OpenART 对外串口 (原误写 12 会 ValueError)

# ==================== 模型加载 ====================
# 卡通物品模型
net_cartoon = "cartoon7600_4.tflite"
labels_cartoon = [line.rstrip() for line in open("/sd/cartoon_character.txt")]
net = tf.load(net_cartoon, load_to_fb=True)

# 数字模型
net_num = "num1.tflite"
labels_num = [line.rstrip() for line in open("/sd/num.txt")]
net_numtest = tf.load(net_num, load_to_fb=True)


letter_list = ['A','B','C','D','E','F','G','H','I','J']
# 物品 -> 字母 对应表
cartoon_to_letter = {
    "00mickey_mouse": "A",
    "01pikachu": "B",
    "02spongebob_squarepants": "C",
    "03pleasant_sheep": "D",
    "04donald_duck": "E",
    "05nezha": "F",
    "06big_head_son": "G",
    "07gg_bond": "H",
    "08calabash_brothers": "I",
    "09grey_wolf": "J"
}

# ==================== 识别参数 ====================
out = 0
outcome_type = [['a',0]]*5
roi = (37, 37, 260, 190)
mode = 0  # 0=空闲 1=物品 2=数字

# ==================== 物品识别 ====================
def recognition(rois):
    global out
    for obj in tf.classify(net, img, roi=rois, min_scale=1.0, scale_mul=0.5):
        lst = sorted(zip(labels_cartoon, obj.output()), key=lambda x: x[1], reverse=True)
        res, score = lst[0]
        outcome_type[out] = [res, score]
        out = (out + 1) % 5

        if out == 0:
            best = max(outcome_type, key=lambda x: x[1])
            if best[1] > 0.7:
                return best[0]
        if score > 0.85:
            out = 0
            return res
    return None

# ==================== 数字识别 ====================
def recognition_num(rois):
    global out
    for obj in tf.classify(net_numtest, img, roi=rois, min_scale=1.0, scale_mul=0.5):
        lst = sorted(zip(labels_num, obj.output()), key=lambda x: x[1], reverse=True)
        res, score = lst[0]
        outcome_type[out] = [res, score]
        out = (out + 1) % 5

        if out == 0:
            best = max(outcome_type, key=lambda x: x[1])
            if best[1] > 0.7:
                return best[0]
        if score > 0.80:
            print(score)
            out = 0
            return res
    return None
number = 0
cartoon = 0
# ==================== 主循环 ====================
while True:
    img = sensor.snapshot()
    #lcd.show_image(img, 232, 230, 0, 0, zoom=2)
    # 串口指令
    if uart.any():
        cmd = uart.read(1)
        print(cmd)
        if cmd == b'\x01':
            mode = 1
            print("Mode set to 1 (cartoon)")
            #uart.write("@OK\r\n")
            #lcd.show_str("MODE: CARTOON  ", 0, 115)
        elif cmd == b'\x02':
            mode = 2
            print("Mode set to 2 (number)")
            #uart.write("@OK\r\n")
            #lcd.show_str("MODE: NUMBER   ", 0, 115)
    '''res = recognition(roi)
    if res:
        print("识别物品:", res)
        send_char = cartoon_to_letter.get(res, "?")
        print("发送:", send_char)
    #            lcd.show_str(send_char, 0, 130)
        uart.write(f"@{send_char}\r\n")
    '''
    # 物品识别 → 输出 A B C D E F G H I J
    if mode == 1:
        res = recognition(roi)
        #cartoon += 1
        #send_char = letter_list[cartoon % 10]
        #uart.write(f"@{send_char}\r\n")
        uart.write(f"@B\r\n")
        mode = 0
        '''if res:
            print("识别物品:", res)
            send_char = cartoon_to_letter.get(res, "?")
            print("发送:", send_char)
#            lcd.show_str(send_char, 0, 130)
            uart.write(f"@{send_char}\r\n")
            mode = 0'''

    # 数字识别 → 输出 0~9
    if mode == 2:
        res = recognition_num(roi)
        #number += 1
        #uart.write(f"@{number}\r\n")
        uart.write(f"@1\r\n")
        mode = 0
        '''if res:
            print("识别数字:", res)
#            lcd.show_str(res, 0, 130)
            uart.write(f"@{res}\r\n")
            mode = 0'''
