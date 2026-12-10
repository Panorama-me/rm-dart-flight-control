import sensor
import time
from pyb import UART
import image
import os
import gc

# mjpeg 用于边录边编码：实测 QVGA 编码+写卡 4.4 ms，比写原始帧的 25.4 ms 快 5.8 倍，
# 单帧从 150 KB 降到 5.6 KB，且文件本身就能用 VLC 直接播。
# 少数固件没带该模块，此时自动退回 ImageIO 原生流（.bin，需要导出才能播）。
try:
    import mjpeg
except ImportError:
    mjpeg = None

print("=== BOOT ===")

# =========================
# UART
# =========================
UART_ID = 3
UART_BAUDRATE = 460800
uart = UART(UART_ID, UART_BAUDRATE, read_buf_len=2048)

# =========================
# 配置
# =========================
RECORD_ENABLE = True
# Native RGB565 ImageIO file stream; no whole-video buffer in RAM.
#
# 录像 / CSV 的停止策略（两者共用 record_should_stop）：
#   1) 收到落地标志（state=8）→ 再录 LANDED_RECORD_TAIL_MS 后停止，debug 与否一致
#   2) 非 debug 且未检出落地 → 发射后 RECORD_MAX_FROM_LAUNCH_MS 兜底
#   3) debug 且未检出落地 → 不设时间停止点，只等落地
#   4) MAX_RECORD_MS 是任何情况下的绝对上限，防止 SD 写满
LANDED_RECORD_TAIL_MS = 100
RECORD_MAX_FROM_LAUNCH_MS = 3000
MAX_RECORD_MS = 30000
# 录像后端模式（通过 RECORD_MODE 切换；RECORD_USE_MJPEG=False 时强制走 bin）：
#   "stream" : 裸 MJPEG 字节流（.mjpeg，逐帧 compress 写二进制文件 + 定期 flush；
#              不依赖 close() 回写 AVI 头，撞击掉电不坏文件，可用 tools/mjpeg_player.py 或 VLC 播放）
#   "avi"    : OpenMV mjpeg.Mjpeg AVI 容器（.mjpeg，剪映等播放器直开，但依赖 close() 回写文件头）
#   "bin"    : ImageIO 原生 RGB565 流（.bin，兜底格式）
RECORD_MODE_STREAM = "stream"
RECORD_MODE_AVI = "avi"
RECORD_MODE_BIN = "bin"
RECORD_MODE = RECORD_MODE_STREAM
# 兼容开关：True 按 RECORD_MODE 执行；False 强制退回 ImageIO 原生 RGB565（.bin）。
# 实测（OPENMV4 / STM32H743, QVGA RGB565, tools/bench_encode.py）：
#   snapshot 25.4 ms（固定成本，与录像无关）
#   ImageIO 原始帧 25.2 ms/帧 150.0 KB
#   MJPEG q=50~60   4.6 ms/帧   5.6 KB
# 存储环节快 5.5 倍。实际帧率还要加上 find_blobs + 叠加 + 串口约 17.9 ms：
#   改造前 25.4+25.2+17.9 = 68.5 ms -> 14.6 fps（实测）
#   改造后 25.4+ 4.6+17.9 = 47.8 ms -> 约 20.9 fps（看叠加层的 xxfps 确认）
RECORD_USE_MJPEG = True
RECORD_JPEG_QUALITY = 60
# 录像前的均值池化倍数。1=原分辨率 320x240；2=160x120。
# MJPEG 在 QVGA 下要同时占住帧缓冲（320*240*2=150 KB）和 JPEG 编码 scratch（约 150 KB），
# fb_alloc 余量本来就卡在边界上——11.15 下午 22 发里只有 2 发 mjpeg 成功，
# 其余全部第一帧就抛 Compression Failed!，降级成 .bin。
# 池化到 1/2 后 scratch 降到约 38 KB，余量拉开 4 倍，实测能稳定跑满帧率。
# 代价：视频 160x120，叠加层文字会糊——遥测 CSV 里有完整数据，不影响事后分析。
# 想看 320x240 就把这里改回 1，但要接受随时可能降级成 .bin。
RECORD_POOL_DIV = 2
# 隔帧录像（2026-12-10 由 66 调至 50，并改用写前时间戳判间隔）：
# 旧版用写后时间戳 + 66 ms 实际退化成 3 帧一录（76 ms，约 12.4 fps）；
# 改为写前时间戳 + 50 ms 后，22+30 ms 稳定落到 2 帧一录（约 18~19 fps），
# 主循环仍保持 ~38 fps，遥测 CSV 保持满 50 Hz。
RECORD_INTERVAL_MS = 50
# 裸 MJPEG 流定期 flush 间隔（毫秒）：撞击掉电时最多损失这一小段尾帧。
RECORD_STREAM_FLUSH_MS = 250
# ImageIO (.bin) 同步间隔（毫秒）
RECORD_SYNC_MS = 1000
TELEM_TIMEOUT_MS = 300
TELEM_LOG_ENABLE = True
# CSV 定期 flush 间隔（2026-12-10 由 1000 降至 200）：
# 12.10 00007 撞击断电时精确截断在 1021 ms（首次 1000 ms flush），后续下降段全丢；
# 降到 200 ms 并配合落地瞬间立即 flush，最大限度保住下降段数据。
TELEM_LOG_SYNC_MS = 200

# 0: no overlay, 1: target box + FPS + state line, 2: full debug text
OVERLAY_LEVEL = 1
# Frames between manual GC runs while the collector is disabled.
# 原来 60 帧（21 fps 下约 2.9 秒）太久：draw_overlay 每帧创建多个格式化字符串，
# 关闭 GC 期间堆被碎片占满，mjpeg 申请 JPEG 缓冲区失败会抛 "Compression Failed!"。
# 20 帧约 1 秒一次，单次 collect 十几毫秒，摊到每帧不到 1 ms。
GC_COLLECT_INTERVAL = 20
# JPEG 编码前要求的最小空闲堆字节数。低于此值先强制回收一次再写。
JPEG_MIN_FREE_BYTES = 28000
# 降级到 ImageIO(.bin) 后的写间隔。原始帧 150 KB，按 21 fps 写要 3.1 MB/s，
# 会把主循环拖死；100 ms 即 10 fps，约 1.5 MB/s，能接受。
RECORD_INTERVAL_BIN_MS = 100

# 模式：由下位机握手决定
MODE_DEFAULT = 0
MODE_PITCH = 1
MODE_YAW = 2
MODE_BOTH = 3
MODE_DEBUG = 4
MODE_NAMES = ("D", "P", "Y", "B", "G")

# 飞行状态：由下位机遥测给出
STATE_READY = 0
STATE_IMU_READY = 1
STATE_SERVO_READY = 2
STATE_LAUNCHED = 3
STATE_ASCENT = 4
STATE_DESCENT = 5
STATE_VISION_ERROR = 6
STATE_DEBUG = 7
STATE_LANDED = 8
STATE_NAMES = ("R", "I", "S", "L", "A", "D", "E", "G", "N")

mode = MODE_BOTH

# =========================
# 图像 / ROI
# =========================
BLOB_ROI = (0, 0, 320, 240)  # snapshot 输出画面；动态 cur_roi 只限制识别搜索
INIT_ROI = (0, 0, 320, 240)
READOUT_ROI = (0, 0, 1280, 960)  # 传感器读出窗口，决定取景范围和放大效果
FOUND_RANGE_X = 40
FOUND_RANGE_Y = 40
THRESHOLDS1 = [(9, 100, -102, -25, 0, 127)]

FRAME_SIZE = sensor.QVGA
PIXFORMAT = sensor.RGB565
EXPOSURE_US = 300
SKIP_FRAMES_MS = 1500

GUIDE_CX = BLOB_ROI[0] + BLOB_ROI[2] // 2
GUIDE_CY = 130

# =========================
# 通信协议
# =========================
VISION_SOF = 0xAA
VISION_EOF = 0xFF
VISION_CRC8_INIT = 0x00
VISION_CRC8_POLY = 0x8C

# 握手：F103 -> OpenMV: A5 MODE FLAGS FE CRC8
#       OpenMV -> F103: 5A MODE FE CRC8
HS_SOF = 0xA5
HS_EOF = 0xFE
HS_FRAME_LEN = 5
ACK_SOF = 0x5A
ACK_FRAME_LEN = 4
RESET_SOF = 0x5B
RESET_FRAME_LEN = 4

# 遥测：F103 -> OpenMV，49 字节
TELEM_SOF = 0x55
TELEM_EOF = 0xFE
TELEM_FRAME_LEN = 49
TELEM_ANGLE_SCALE = 100.0
TELEM_GYRO_SCALE = 10.0
TELEM_LOS_SCALE = 100.0
TELEM_SERVO_SCALE = 10.0
TELEM_ACCEL_SCALE = 100.0
TELEM_RATE_SCALE = 100.0
TELEM_US_SCALE = 1.0

T_GYRO_X_H = 1
T_GYRO_X_L = 2
T_GYRO_Y_H = 3
T_GYRO_Y_L = 4
T_GYRO_Z_H = 5
T_GYRO_Z_L = 6
T_PITCH_H = 7
T_PITCH_L = 8
T_YAW_H = 9
T_YAW_L = 10
T_ROLL_H = 11
T_ROLL_L = 12
T_OUT_PITCH_H = 13
T_OUT_PITCH_L = 14
T_OUT_YAW_H = 15
T_OUT_YAW_L = 16
T_OUT_ROLL_H = 17
T_OUT_ROLL_L = 18
T_MODE_INDEX = 19
T_STATE_INDEX = 20
T_FLAGS_INDEX = 21
T_LOS_YAW_H = 22
T_LOS_YAW_L = 23
T_LOS_PITCH_H = 24
T_LOS_PITCH_L = 25
T_SERVO1_H = 26
T_SERVO1_L = 27
T_SERVO2_H = 28
T_SERVO2_L = 29
T_SERVO3_H = 30
T_SERVO3_L = 31
T_SERVO4_H = 32
T_SERVO4_L = 33
T_DBG_FLAGS_INDEX = 34
T_A_MEAS_H = 35
T_A_MEAS_L = 36
T_A_CMD_H = 37
T_A_CMD_L = 38
T_PN_OMEGA_H = 39
T_PN_OMEGA_L = 40
T_VIS_RATE_H = 41
T_VIS_RATE_L = 42
T_VIS_X_H = 43
T_VIS_X_L = 44
T_VIS_Y_H = 45
T_VIS_Y_L = 46
T_EOF_INDEX = 47
T_CRC_INDEX = 48

F_LINK_VALID = 0x01
F_TARGET_VALID = 0x02
F_IMU_READY = 0x04
F_HANDSHAKE_DONE = 0x08
F_OUTPUT_VALID = 0x10
F_DBG_ALWAYS_ON = 0x40   # 固件版本标记：调试量每周期更新（2026-11-18 22:39 起）

# [DEBUG] 发送统计
TX_SKIP_COUNT = 0
TX_SLOW_COUNT = 0
TX_SLOW_MS = 20

TELEM_BUF_LIMIT = 200


# =========================
# 数据结构
# =========================
class BlobData:
    def __init__(self, x=0, y=0, w=0, h=0):
        self.x = x
        self.y = y
        self.w = w
        self.h = h

    def area(self):
        return self.w * self.h

    def cx(self):
        return self.x + self.w // 2

    def cy(self):
        return self.y + self.h // 2


# =========================
# CRC8
# =========================
def crc8_lsb(data, start=0, end=None):
    if end is None:
        end = len(data)
    crc = VISION_CRC8_INIT
    for i in range(start, end):
        crc ^= data[i]
        for _ in range(8):
            if crc & 0x01:
                crc = ((crc >> 1) ^ VISION_CRC8_POLY) & 0xFF
            else:
                crc >>= 1
    return crc


def s16(hi, lo):
    v = (hi << 8) | lo
    if v & 0x8000:
        v -= 0x10000
    return v


def mode_name(m):
    if 0 <= m < len(MODE_NAMES):
        return MODE_NAMES[m]
    return "?"


def state_name(s):
    if 0 <= s < len(STATE_NAMES):
        return STATE_NAMES[s]
    return "?"


# =========================
# 握手：等待下位机，回 ACK
# =========================
def wait_for_handshake():
    global mode

    # 通知 F103 清除上一次握手锁存，允许重新握手
    reset = bytearray([RESET_SOF, RESET_SOF, RESET_SOF])
    reset.append(crc8_lsb(reset))
    for _ in range(3):
        uart.write(reset)
        time.sleep_ms(5)
    time.sleep_ms(5)
    while uart.any():
        uart.read()

    buf = bytearray()
    idx = 0
    last_rx_print = 0
    last_wait_print = time.ticks_ms()
    print("waiting handshake...")

    while True:
        n = uart.any()
        if n:
            data = uart.read(n)
            if data:
                buf.extend(data)
                nowp = time.ticks_ms()
                if time.ticks_diff(nowp, last_rx_print) > 2000:
                    print("rx first bytes:", data[:8])
                    last_rx_print = nowp

        while len(buf) - idx >= HS_FRAME_LEN:
            if buf[idx] != HS_SOF:
                idx += 1
                continue

            if (buf[idx + 3] != HS_EOF or
                    crc8_lsb(buf, idx, idx + 4) != buf[idx + 4]):
                idx += 1
                continue

            m = buf[idx + 1]
            if m > MODE_DEBUG:
                idx += HS_FRAME_LEN
                continue

            mode = m
            ack = bytearray([ACK_SOF, mode, HS_EOF])
            ack.append(crc8_lsb(ack))

            # 连发 3 次，降低 ACK 丢失概率
            for _ in range(3):
                uart.write(ack)
                time.sleep_ms(2)

            # 清掉握手残留
            time.sleep_ms(5)
            while uart.any():
                uart.read()

            print("handshake ok, mode =", mode)
            return mode

        if idx:
            buf = buf[idx:]
            idx = 0

        if time.ticks_diff(time.ticks_ms(), last_wait_print) > 1000:
            print("still waiting, buf_len =", len(buf))
            last_wait_print = time.ticks_ms()

        time.sleep_ms(5)


# =========================
# 遥测解析
# =========================
telem_buf = bytearray()
telem_idx = 0

telem_gyro_x = 0.0
telem_gyro_y = 0.0
telem_gyro_z = 0.0
telem_pitch = 0.0
telem_yaw = 0.0
telem_roll = 0.0
telem_out_pitch = 0.0
telem_out_yaw = 0.0
telem_out_roll = 0.0
telem_mode = MODE_BOTH
telem_state = STATE_READY
telem_flags = 0
telem_los_yaw = 0.0
telem_los_pitch = 0.0
telem_servo = [0.0, 0.0, 0.0, 0.0]
telem_dbg_flags = 0
telem_a_meas = 0.0
telem_a_cmd = 0.0
telem_pn_omega = 0.0
telem_vis_rate = 0.0
telem_vis_x = 0
telem_vis_y = 0
telem_link = 0
telem_last_ms = 0
telem_ok_printed = False
fw_marker_warned = False
last_no_link_print = 0
telem_frames = 0
flight_seen = False
descent_seen_ms = None
landed_seen_ms = None


def poll_telemetry():
    global telem_buf, telem_idx
    global telem_gyro_x, telem_gyro_y, telem_gyro_z
    global telem_pitch, telem_yaw, telem_roll
    global telem_out_pitch, telem_out_yaw, telem_out_roll
    global telem_mode, telem_state, telem_flags
    global telem_los_yaw, telem_los_pitch, telem_dbg_flags
    global telem_a_meas, telem_a_cmd, telem_pn_omega
    global telem_vis_rate, telem_vis_x, telem_vis_y
    global telem_link, telem_last_ms
    global telem_ok_printed, last_no_link_print
    global fw_marker_warned
    global telem_frames
    global mode
    global flight_seen, descent_seen_ms, landed_seen_ms, record_done
    global telem_log_done, telem_landed_flushed

    got = 0
    n = uart.any()
    if n:
        data = uart.read(n)
        if data:
            telem_buf.extend(data)
            if (not telem_link) and (
                    time.ticks_diff(time.ticks_ms(), last_no_link_print) > 500):
                print("telem rx:", data[:8])
                last_no_link_print = time.ticks_ms()

    while len(telem_buf) - telem_idx >= TELEM_FRAME_LEN:
        if telem_buf[telem_idx] != TELEM_SOF:
            telem_idx += 1
            continue

        if (telem_buf[telem_idx + T_EOF_INDEX] != TELEM_EOF or
                crc8_lsb(telem_buf, telem_idx,
                         telem_idx + T_CRC_INDEX) !=
                telem_buf[telem_idx + T_CRC_INDEX]):
            telem_idx += 1
            continue

        b = telem_idx
        telem_gyro_x = s16(telem_buf[b + T_GYRO_X_H],
                           telem_buf[b + T_GYRO_X_L]) / TELEM_GYRO_SCALE
        telem_gyro_y = s16(telem_buf[b + T_GYRO_Y_H],
                           telem_buf[b + T_GYRO_Y_L]) / TELEM_GYRO_SCALE
        telem_gyro_z = s16(telem_buf[b + T_GYRO_Z_H],
                           telem_buf[b + T_GYRO_Z_L]) / TELEM_GYRO_SCALE

        telem_pitch = s16(telem_buf[b + T_PITCH_H],
                          telem_buf[b + T_PITCH_L]) / TELEM_ANGLE_SCALE
        telem_yaw = s16(telem_buf[b + T_YAW_H],
                        telem_buf[b + T_YAW_L]) / TELEM_ANGLE_SCALE
        telem_roll = s16(telem_buf[b + T_ROLL_H],
                         telem_buf[b + T_ROLL_L]) / TELEM_ANGLE_SCALE

        telem_out_pitch = s16(telem_buf[b + T_OUT_PITCH_H],
                              telem_buf[b + T_OUT_PITCH_L]) / TELEM_ANGLE_SCALE
        telem_out_yaw = s16(telem_buf[b + T_OUT_YAW_H],
                            telem_buf[b + T_OUT_YAW_L]) / TELEM_ANGLE_SCALE
        telem_out_roll = s16(telem_buf[b + T_OUT_ROLL_H],
                             telem_buf[b + T_OUT_ROLL_L]) / TELEM_ANGLE_SCALE

        telem_mode = telem_buf[b + T_MODE_INDEX]
        telem_state = telem_buf[b + T_STATE_INDEX]
        telem_flags = telem_buf[b + T_FLAGS_INDEX]
        if not fw_marker_warned:
            fw_marker_warned = True
            if not (telem_flags & F_DBG_ALWAYS_ON):
                print("[WARN] 固件较旧：调试量只在下降段更新，"
                      "地面/DEBUG 态 a_meas/pn_omega/yaw_u 恒为 0，请重烧")
        telem_los_yaw = s16(telem_buf[b + T_LOS_YAW_H],
                            telem_buf[b + T_LOS_YAW_L]) / TELEM_LOS_SCALE
        telem_los_pitch = s16(telem_buf[b + T_LOS_PITCH_H],
                              telem_buf[b + T_LOS_PITCH_L]) / TELEM_LOS_SCALE
        telem_servo[0] = s16(telem_buf[b + T_SERVO1_H],
                             telem_buf[b + T_SERVO1_L]) / TELEM_SERVO_SCALE
        telem_servo[1] = s16(telem_buf[b + T_SERVO2_H],
                             telem_buf[b + T_SERVO2_L]) / TELEM_SERVO_SCALE
        telem_servo[2] = s16(telem_buf[b + T_SERVO3_H],
                             telem_buf[b + T_SERVO3_L]) / TELEM_SERVO_SCALE
        telem_servo[3] = s16(telem_buf[b + T_SERVO4_H],
                             telem_buf[b + T_SERVO4_L]) / TELEM_SERVO_SCALE
        telem_dbg_flags = telem_buf[b + T_DBG_FLAGS_INDEX]
        # 2026-11-19 起这两个槽位改报：dpsi（best-launch，度）与攻角偏置（度）。
        telem_a_meas = s16(telem_buf[b + T_A_MEAS_H],
                           telem_buf[b + T_A_MEAS_L]) / TELEM_ACCEL_SCALE
        telem_a_cmd = s16(telem_buf[b + T_A_CMD_H],
                          telem_buf[b + T_A_CMD_L]) / TELEM_ACCEL_SCALE
        telem_pn_omega = s16(telem_buf[b + T_PN_OMEGA_H],
                             telem_buf[b + T_PN_OMEGA_L]) / TELEM_RATE_SCALE
        # 2026-11-20 起：yaw_u 槽改报惯性视线角速率，并新增绿灯像素坐标
        telem_vis_rate = s16(telem_buf[b + T_VIS_RATE_H],
                             telem_buf[b + T_VIS_RATE_L]) / TELEM_RATE_SCALE
        telem_vis_x = s16(telem_buf[b + T_VIS_X_H], telem_buf[b + T_VIS_X_L])
        telem_vis_y = s16(telem_buf[b + T_VIS_Y_H], telem_buf[b + T_VIS_Y_L])

        # Latch the flight transitions from every valid UART frame. The camera
        # loop may skip a short LAUNCHED state while writing an image frame.
        if STATE_LAUNCHED <= telem_state <= STATE_DESCENT:
            # 新一轮起飞：若上一轮的落地标志还在，先清干净。
            # 否则 record_should_stop 会拿旧时间戳立即返回 True，
            # 录像只写出文件头（约 1 KB）就结束；同时必须复位 telem_log_done，
            # 否则不重启 OpenMV 连续发射第二发时 CSV 会永久停写并与录像错号。
            if landed_seen_ms is not None:
                if telem_log_stream is not None:
                    stop_telemetry_log()
                landed_seen_ms = None
                descent_seen_ms = None
                record_done = False
                telem_log_done = False
                telem_landed_flushed = False
            flight_seen = True
        if telem_state == STATE_DESCENT and descent_seen_ms is None:
            descent_seen_ms = time.ticks_ms()
        if telem_state == STATE_LANDED and landed_seen_ms is None:
            landed_seen_ms = time.ticks_ms()

        if telem_mode <= MODE_DEBUG:
            mode = telem_mode

        telem_idx += TELEM_FRAME_LEN
        got += 1
        append_telemetry_log(time.ticks_ms(), telem_frames + got)

    if telem_idx:
        telem_buf = telem_buf[telem_idx:]
        telem_idx = 0

    if len(telem_buf) > TELEM_BUF_LIMIT:
        print("[DEBUG] telem_buf overflow:", len(telem_buf))
        telem_buf = bytearray()
        telem_idx = 0

    now = time.ticks_ms()
    if got:
        telem_frames += got
        telem_last_ms = now
        telem_link = 1
        if not telem_ok_printed:
            print("telemetry ok")
            telem_ok_printed = True
    elif telem_link and (time.ticks_diff(now, telem_last_ms) > TELEM_TIMEOUT_MS):
        telem_link = 0

    update_telemetry_log(now)


# =========================
# 上行目标帧
# =========================
# 预分配发送缓冲：每帧新建 bytearray 会产生垃圾，飞行中触发 GC 造成帧抖动。
TX_FRAME = bytearray(8)
TX_FRAME[0] = VISION_SOF
TX_FRAME[6] = VISION_EOF


def send_frame(dx, dy, recognized):
    global TX_SKIP_COUNT, TX_SLOW_COUNT

    if not uart.txdone():
        TX_SKIP_COUNT += 1
        return

    TX_FRAME[1] = (dx >> 8) & 0xFF
    TX_FRAME[2] = dx & 0xFF
    TX_FRAME[3] = (dy >> 8) & 0xFF
    TX_FRAME[4] = dy & 0xFF
    TX_FRAME[5] = 1 if recognized else 0
    TX_FRAME[7] = crc8_lsb(TX_FRAME, 0, 7)

    t0 = time.ticks_ms()
    uart.write(TX_FRAME)
    dt = time.ticks_diff(time.ticks_ms(), t0)

    if dt > TX_SLOW_MS:
        TX_SLOW_COUNT += 1
        print("[DEBUG] write slow:", dt, "ms, tx_skip:", TX_SKIP_COUNT)


def send_target(dx, dy):
    send_frame(dx, dy, 1)


def send_no_target():
    send_frame(0, 0, 0)


# =========================
# 时间域中值滤波
# =========================
# 窗口 1 帧（2026-11-20 由 3 降为 1，旁路中值滤波）：
# 3 帧中值对运动目标白加 1 整帧纯群延迟（26~31 fps 下 32~38 ms）；
# 下位机已切至方案 A 惯性系 KF（带 ±6° 创新量门限），单帧跳变由 STM32 门限接管。
MED_WIN = 1
cx_hist = []
cy_hist = []


def median_of(vals):
    s = sorted(vals)
    return s[len(s) // 2]


def temporal_median(cx, cy):
    cx_hist.append(cx)
    cy_hist.append(cy)
    if len(cx_hist) > MED_WIN:
        cx_hist.pop(0)
        cy_hist.pop(0)
    if len(cx_hist) < MED_WIN:
        return cx, cy
    return median_of(cx_hist), median_of(cy_hist)


# =========================
# 内录
# =========================
led = None
record_dir = None
record_path = None
record_name = None
record_stream = None
recording = False
record_is_mjpeg = False
record_active_mode = RECORD_MODE_BIN
# MJPEG（裸流或 AVI）写入失败过一次后置 True，之后一律用 ImageIO 写 .bin。
# 这样即使编码路径在这块板子上有问题，也还能拿到原始帧。
record_fallback_bin = False
# 本次录像已成功写入的帧数。零帧 + 224 字节就是「一帧都没写进去」的铁证。
record_frames = 0
# 实际使用的写间隔：MJPEG 用 RECORD_INTERVAL_MS，降级后换成 RECORD_INTERVAL_BIN_MS
record_interval_ms = RECORD_INTERVAL_MS
record_done = False
record_start_ms = None
record_last_write_ms = None
record_last_sync_ms = None
record_landed_flushed = False
record_pool_err_logged = False
# 延迟到下一帧再写 record_err.txt 的 start 事件，避免起飞首帧与建文件/首帧编码叠加卡死。
record_pending_start_event = None
# 开机预扫并缓存下一可用编号，避免起飞瞬间在主循环里做多次 os.stat 扫号。
next_telem_num = None
next_rec_num = None
telem_log_stream = None
telem_log_path = None
telem_log_start_ms = None
telem_log_last_sync_ms = None
telem_log_done = False
telem_landed_flushed = False

# SD 同步/flush 失败次数。同步只是掉电保险，失败不能让录制或记录中止，
# 但要能在叠加层里看见，否则出了问题只能事后反推。
record_sync_err = 0
telem_log_sync_err = 0


def find_next_telemetry_num(dir_path, start_n=1):
    base = dir_path.rstrip("/") if dir_path else "."
    n = max(1, start_n)
    while n < 100000:
        path = "%s/telem_%05d.csv" % (base, n)
        try:
            os.stat(path)
            n += 1
        except OSError:
            return n
    raise OSError("telemetry log file numbers exhausted")


def next_telemetry_path(dir_path):
    global next_telem_num
    base = dir_path.rstrip("/") if dir_path else "."
    start_n = next_telem_num if next_telem_num is not None else 1
    n = find_next_telemetry_num(dir_path, start_n)
    next_telem_num = n + 1
    return "%s/telem_%05d.csv" % (base, n)


def find_next_record_num(dir_path, start_n=1):
    base = dir_path.rstrip("/") if dir_path else "."
    n = max(1, start_n)
    while n < 100000:
        # 两种扩展名都查一遍：换格式后不能和旧文件撞号，否则会覆盖上次的录像
        taken = False
        for e in (".mjpeg", ".bin"):
            try:
                os.stat("%s/rec_%05d%s" % (base, n, e))
                taken = True
                break
            except OSError:
                pass
        if not taken:
            return n
        n += 1
    raise OSError("record file numbers exhausted")


def prepare_record_paths(dir_path):
    """开机地面待发态预扫可用文件编号，消除起飞首帧循环 os.stat 的卡顿。"""
    global next_telem_num, next_rec_num
    if dir_path is None:
        return
    try:
        next_telem_num = find_next_telemetry_num(dir_path, 1)
    except Exception:
        next_telem_num = None
    try:
        next_rec_num = find_next_record_num(dir_path, 1)
    except Exception:
        next_rec_num = None


def stop_telemetry_log():
    global telem_log_stream
    if telem_log_stream is not None:
        try:
            telem_log_stream.close()
        except Exception as e:
            print("[DEBUG] telem log close err:", e)
        telem_log_stream = None


def append_telemetry_log(now_ms, frame_number):
    global telem_log_stream, telem_log_path
    global telem_log_start_ms, telem_log_last_sync_ms, telem_log_done
    global telem_landed_flushed

    if not TELEM_LOG_ENABLE or record_dir is None or telem_log_done:
        return
    if telem_log_stream is None:
        if not ((STATE_LAUNCHED <= telem_state <= STATE_DESCENT) or
                telem_state == STATE_DEBUG):
            return
        stream = None
        try:
            path = next_telemetry_path(record_dir)
            stream = open(path, "w")
            stream.write("t_ms,frame,mode,state,flags,gx_dps,gy_dps,gz_dps,"
                         "pitch_deg,yaw_deg,roll_deg,out_pitch_deg,"
                         "out_yaw_deg,out_roll_deg,los_yaw_deg,los_pitch_deg,"
                         "s1_deg,s2_deg,s3_deg,s4_deg,"
                         "yaw_best_rel_deg,a_cmd_ms2,aoa_gain_deg,"
                         "vis_rate_dps,vis_x_px,vis_y_px\n")
        except Exception as e:
            if stream is not None:
                try:
                    stream.close()
                except Exception:
                    pass
            telem_log_done = True
            print("[DEBUG] telem log open err:", e)
            return
        telem_log_stream = stream
        telem_log_path = path
        telem_log_start_ms = now_ms
        telem_log_last_sync_ms = now_ms
        telem_landed_flushed = False
        print("telemetry log start:", path)

    try:
        telem_log_stream.write(
            "%d,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,"
            "%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.1f,%.1f,%d,%d\n"
            % (time.ticks_diff(now_ms, start), frame_number,
               telem_mode, telem_state, telem_flags,
               telem_gyro_x, telem_gyro_y, telem_gyro_z,
               telem_pitch, telem_yaw, telem_roll,
               telem_out_pitch, telem_out_yaw, telem_out_roll,
               telem_los_yaw, telem_los_pitch,
               telem_servo[0], telem_servo[1],
               telem_servo[2], telem_servo[3],
               telem_a_meas, telem_a_cmd, telem_pn_omega,
               telem_vis_rate, telem_vis_x, telem_vis_y))
    except Exception as e:
        print("[DEBUG] telem log write err:", e)
        stop_telemetry_log()
        telem_log_done = True


def record_should_stop(now_ms, start_ms):
    """录像与 CSV 共用的停止判据。

    1) 收到落地标志 → 落地后再等 LANDED_RECORD_TAIL_MS 停止，debug 与否一致
    2) 非 debug 且未检出落地 → 发射后 RECORD_MAX_FROM_LAUNCH_MS 兜底
    3) debug 且未检出落地 → 不设时间停止点，只等落地
    4) MAX_RECORD_MS 是任何情况下的绝对上限，防止 SD 写满
    """
    # 只认本次录像开始之后发生的落地。上一轮遗留的落地标志时间戳早于
    # start_ms，ticks_diff 为负，会被忽略——否则录像一启动就立即结束。
    if (landed_seen_ms is not None and
            time.ticks_diff(landed_seen_ms, start_ms) >= 0):
        return time.ticks_diff(
            now_ms,
            time.ticks_add(landed_seen_ms, LANDED_RECORD_TAIL_MS)) >= 0

    if telem_state != STATE_DEBUG:
        if time.ticks_diff(
                now_ms,
                time.ticks_add(start_ms, RECORD_MAX_FROM_LAUNCH_MS)) >= 0:
            return True

    return time.ticks_diff(
        now_ms, time.ticks_add(start_ms, MAX_RECORD_MS)) >= 0


def update_telemetry_log(now_ms):
    global telem_log_last_sync_ms, telem_log_done, telem_log_sync_err
    global telem_landed_flushed
    if telem_log_stream is None:
        return

    if record_should_stop(now_ms, telem_log_start_ms):
        stop_telemetry_log()
        telem_log_done = True
        print("telemetry log stop")
        return

    # 落地瞬间立刻 flush 一次，不等 LANDED_RECORD_TAIL_MS，防止撞击断电丢掉下降段。
    landed_now = (landed_seen_ms is not None and
                  time.ticks_diff(landed_seen_ms, telem_log_start_ms) >= 0 and
                  not telem_landed_flushed)
    if (landed_now or
            time.ticks_diff(now_ms, telem_log_last_sync_ms) >= TELEM_LOG_SYNC_MS):
        # 先推进时间戳：失败也只等下一个周期再试，避免每帧刷屏
        telem_log_last_sync_ms = now_ms
        if landed_now:
            telem_landed_flushed = True
        try:
            telem_log_stream.flush()
        except Exception as e:
            # flush 只是掉电时少丢数据的保险，失败不该中止记录。
            # 真正致命的是写不进去（见 append_telemetry_log 的 write 异常）。
            telem_log_sync_err += 1
            print("[DEBUG] telem log flush err:", e)


def pick_record_dir():
    # QVGA RGB565 uses about 154 KB/frame. Record to a writable SD card.
    for d in ("/sdcard", "/sd"):
        try:
            os.listdir(d)
            probe = d + "/.record_probe"
            with open(probe, "wb") as f:
                f.write(b"ok")
            os.remove(probe)
            return d
        except Exception:
            continue
    return None


def log_record_event(stage, text, ts_ms=None):
    """把录像事件写进 SD 卡上的文本文件。

    现场往往没有串口，print 出来的信息会丢。写到卡上，飞完插电脑就能看到。
    stage 取值：start / stop / open / write / retry / pool。
    start 和 stop 都会记，所以哪怕文件只有 224 字节（零帧），
    也能从日志里看出是「开完就停」还是「第一帧写失败」。
    """
    if record_dir is None:
        return
    if ts_ms is None:
        ts_ms = time.ticks_ms()
    # 不用 with：显式 open/close 与 telem log 的写法一致，
    # 而且任何一步失败都只吞掉这一行日志，不影响录像主流程。
    stream = None
    try:
        stream = open(record_dir + "/record_err.txt", "a")
        stream.write("%d,%s,%s\n" % (ts_ms, stage, text))
    except Exception:
        pass
    finally:
        if stream is not None:
            try:
                stream.close()
            except Exception:
                pass


def flush_pending_record_start_event():
    global record_pending_start_event
    if record_pending_start_event is not None:
        ts_ms, text = record_pending_start_event
        record_pending_start_event = None
        log_record_event("start", text, ts_ms=ts_ms)


def log_record_error(stage, exc):
    """录像异常日志，等价于 log_record_event(stage, str(exc))。"""
    log_record_event(stage, exc)


def resolve_record_mode():
    """解析当前实际生效的录像后端：stream / avi / bin。"""
    if record_fallback_bin or (not RECORD_USE_MJPEG):
        return RECORD_MODE_BIN
    if RECORD_MODE == RECORD_MODE_BIN:
        return RECORD_MODE_BIN
    if RECORD_MODE == RECORD_MODE_AVI:
        return RECORD_MODE_AVI if mjpeg is not None else RECORD_MODE_BIN
    return RECORD_MODE_STREAM


def record_extension():
    """当前录像扩展名：stream 与 avi 均用 .mjpeg，原生流用 .bin。

    降级后必须返回 .bin，否则会用 ImageIO 写出一个扩展名叫 .mjpeg、
    内容却是原始 RGB565 的文件，播放器和导出脚本都会认错。
    """
    return ".bin" if resolve_record_mode() == RECORD_MODE_BIN else ".mjpeg"


def next_record_path(dir_path):
    global next_rec_num
    base = dir_path.rstrip("/") if dir_path else "."
    ext = record_extension()
    start_n = next_rec_num if next_rec_num is not None else 1
    n = find_next_record_num(dir_path, start_n)
    next_rec_num = n + 1
    return "%s/rec_%05d%s" % (base, n, ext)


def encode_jpeg_bytes(img, quality):
    """把 OpenMV Image 编码成原始 JPEG 字节视图（零拷贝优先），供裸 MJPEG 流写入。"""
    if hasattr(img, "compress"):
        jimg = img.compress(quality=quality)
        if jimg is None:
            jimg = img
    elif hasattr(img, "to_jpeg"):
        jimg = img.to_jpeg(quality=quality)
        if jimg is None:
            jimg = img
    else:
        raise OSError("image has no compress/to_jpeg")
    if hasattr(jimg, "bytearray"):
        return jimg.bytearray()
    return jimg


def open_avi_mjpeg(path):
    """构造 OpenMV AVI MJPEG 写流，池化开启时传入缩减后的宽高。"""
    if RECORD_POOL_DIV > 1:
        w = BLOB_ROI[2] // RECORD_POOL_DIV
        h = BLOB_ROI[3] // RECORD_POOL_DIV
        try:
            return mjpeg.Mjpeg(path, width=w, height=h)
        except TypeError:
            # 兼容不接受 width/height 关键字参数的旧固件或测试桩
            return mjpeg.Mjpeg(path)
    return mjpeg.Mjpeg(path)


def start_recording():
    global record_path, record_name, record_stream
    global recording, record_start_ms, record_is_mjpeg, record_active_mode
    global record_frames, record_last_write_ms, record_last_sync_ms
    global landed_seen_ms, descent_seen_ms, record_interval_ms
    global record_landed_flushed, record_pool_err_logged
    global record_pending_start_event

    if not RECORD_ENABLE or record_dir is None:
        return

    # 开录前清掉上一轮的落地/下降标志。起飞分支已经清过一次，
    # 这里再兜一层：任何路径走到 start_recording 都从干净状态开始，
    # 保证 record_should_stop 不会拿旧时间戳在第一帧之前就把录像掐掉。
    landed_seen_ms = None
    descent_seen_ms = None

    active_mode = resolve_record_mode()
    path = next_record_path(record_dir)
    try:
        if active_mode == RECORD_MODE_STREAM:
            stream = open(path, "wb")
        elif active_mode == RECORD_MODE_AVI:
            stream = open_avi_mjpeg(path)
        else:
            stream = image.ImageIO(path, "w")
    except Exception as e:
        print("[DEBUG] record open fail:", e)
        log_record_error("open", e)
        return

    record_stream = stream
    record_path = path
    record_name = path.split("/")[-1]
    record_active_mode = active_mode
    record_is_mjpeg = (active_mode != RECORD_MODE_BIN)
    record_interval_ms = (RECORD_INTERVAL_MS if record_is_mjpeg
                          else RECORD_INTERVAL_BIN_MS)
    recording = True
    record_frames = 0
    record_start_ms = time.ticks_ms()
    record_last_write_ms = None
    record_last_sync_ms = record_start_ms
    record_landed_flushed = False
    record_pool_err_logged = False
    # 延迟到下一帧非写卡周期再落盘 start 日志，避免起飞首帧与建文件/首帧编码叠加卡死。
    record_pending_start_event = (
        record_start_ms,
        "%s fmt=%s div=%d" % (path, active_mode,
                              RECORD_POOL_DIV if record_is_mjpeg else 1),
    )

    if led is not None:
        led.on()

    print("record start:", path, active_mode)


def stop_recording(reason="?"):
    global record_stream, recording

    # 先把尚未落盘的 start 日志补齐，确保日志里永远 start 在 stop 之前。
    flush_pending_record_start_event()

    # 无论哪条路径停，都留下「停的原因 + 已写帧数」。
    # 零帧就是第一帧都没写进去，跟「写到一半被打断」能区分开。
    log_record_event("stop", "%s frames=%d reason=%s" %
                     (record_name, record_frames, reason))

    if record_stream is not None:
        try:
            record_stream.close()
        except Exception as e:
            print("[DEBUG] record close err:", e)

    record_stream = None
    recording = False

    if led is not None:
        led.off()

    print("record stop")


def write_record_frame(img):
    """按当前后端写入单帧图像；供首次尝试与 GC 重试共用。"""
    if record_active_mode == RECORD_MODE_STREAM:
        data = encode_jpeg_bytes(img, RECORD_JPEG_QUALITY)
        record_stream.write(data)
    elif record_active_mode == RECORD_MODE_AVI:
        record_stream.write(img, quality=RECORD_JPEG_QUALITY)
    else:
        record_stream.write(img)


def update_recording(img):
    global recording, record_done, record_frames
    global record_last_write_ms, record_last_sync_ms, record_sync_err
    global record_is_mjpeg, record_fallback_bin, record_interval_ms
    global record_landed_flushed, record_pool_err_logged, next_rec_num

    if not RECORD_ENABLE:
        return

    if not recording:
        # 起飞段（3..5）或调试状态（7）都可以启动录像。
        # 台架调试时不会发射，靠 telem_state == STATE_DEBUG 这一条兜住。
        if (not record_done) and (flight_seen or telem_state == STATE_DEBUG):
            start_recording()
        if not recording:
            return

    if record_stream is None:
        recording = False
        return

    now = time.ticks_ms()
    if record_should_stop(now, record_start_ms):
        stop_recording("should_stop")
        record_done = True
        return

    if (record_interval_ms > 0 and record_last_write_ms is not None and
            time.ticks_diff(now, record_last_write_ms) < record_interval_ms):
        # 利用跳过写帧的空闲周期把延迟的 start 日志落盘，不拖慢起飞首帧。
        flush_pending_record_start_event()
        return

    # 若 interval=0 或长时间跳帧后再次写帧，在写第 2 帧前也补落盘 start 日志。
    if record_frames >= 1:
        flush_pending_record_start_event()

    # 注意：Compression Failed! 缺的是 fb_alloc 帧缓冲池，不是 gc 管的堆。
    # mem_free 预检看不到 fb_alloc，对这个错误基本无效——留着只当顺带防一下
    # Python 侧真的 OOM。真正的兜底是下面的 .bin 降级。
    if (record_is_mjpeg and hasattr(gc, "mem_free") and
            gc.mem_free() < JPEG_MIN_FREE_BYTES):
        gc.enable()
        gc.collect()
        gc.disable()

    # 录像前把画面均值池化，给 JPEG 编码器腾出 fb_alloc（见 RECORD_POOL_DIV 注释）。
    # 只对 mjpeg（stream/avi）做：.bin 走原始帧，池化会让 150 KB 的帧缩成 38 KB，反而丢了分辨率。
    # 必须接住返回值（部分固件 mean_pool 返回新图像对象），且出错记日志不再静默吞掉。
    # 这一步必须在两次 write 尝试之前完成，否则重试时会再池化一次变成 80x60。
    if record_is_mjpeg and RECORD_POOL_DIV > 1 and hasattr(img, "mean_pool"):
        try:
            pooled = img.mean_pool(RECORD_POOL_DIV, RECORD_POOL_DIV)
            if pooled is not None:
                img = pooled
        except Exception as e:
            if not record_pool_err_logged:
                record_pool_err_logged = True
                log_record_error("pool", e)
                print("[DEBUG] record mean_pool err:", e)

    write_ok = False
    write_err = None
    try:
        write_record_frame(img)
        write_ok = True
        record_frames += 1
    except Exception:
        # 先 GC 重试一次：对 Python 堆 OOM 有效，对 fb_alloc 不足无效。
        # 再失败就删残片、降级写 .bin，那才是真正能兜住的一层。
        gc.enable()
        gc.collect()
        gc.disable()
        try:
            write_record_frame(img)
            write_ok = True
            record_frames += 1
            log_record_event("retry", "%s frame=%d ok" % (record_name, record_frames))
            print("[DEBUG] record write retry ok after gc")
        except Exception as e2:
            write_err = e2

    if not write_ok:
        # 两次都失败：写失败会破坏当前流，重试没有意义。
        print("[DEBUG] record write err:", write_err)
        log_record_error("write", write_err)
        was_mjpeg = record_is_mjpeg
        failed_path = record_path
        stop_recording("write_fail")
        if was_mjpeg and (not record_fallback_bin):
            # MJPEG 写不进去：删掉残片，改成 ImageIO 重新开一段，至少能拿到画面。
            record_fallback_bin = True
            try:
                os.remove(failed_path)
            except Exception:
                pass
            # 残片已删，退回编号缓存以便 .bin 复用同一发号
            next_rec_num = None
            print("[DEBUG] mjpeg unusable, falling back to ImageIO")
            start_recording()
            return
        record_done = True
        return

    # 记录写前时间戳 now 而非写后 ticks_ms()，避免把 10 ms 写卡耗时算进间隔导致掉档成 3 帧一录。
    record_last_write_ms = now

    sync_now = time.ticks_ms()
    landed_now = (landed_seen_ms is not None and
                  time.ticks_diff(landed_seen_ms, record_start_ms) >= 0 and
                  not record_landed_flushed)
    sync_period = (RECORD_STREAM_FLUSH_MS
                   if record_active_mode == RECORD_MODE_STREAM
                   else RECORD_SYNC_MS)

    if (landed_now or
            time.ticks_diff(sync_now, record_last_sync_ms) >= sync_period):
        # sync/flush 只是掉电保险。失败就跳过这一次，下个周期再试——
        # 绝不能因为一次同步失败就结束整段录像。
        record_last_sync_ms = sync_now
        if landed_now:
            record_landed_flushed = True
        try:
            if record_active_mode == RECORD_MODE_STREAM:
                if hasattr(record_stream, "flush"):
                    record_stream.flush()
            elif hasattr(record_stream, "sync"):
                record_stream.sync()
            elif (not record_is_mjpeg) and hasattr(os, "sync"):
                # AVI 模式下单帧较小，飞行中不做全盘 os.sync() 阻塞；
                # 仅在 .bin 或落地瞬间尽量刷盘。
                os.sync()
            elif landed_now and hasattr(os, "sync"):
                os.sync()
        except Exception as e:
            record_sync_err += 1
            print("[DEBUG] record sync err:", e)


# =========================
# 传感器
# =========================
def init_sensor():
    for attempt in range(3):
        try:
            sensor.reset()
            sensor.set_pixformat(PIXFORMAT)
            sensor.set_framesize(FRAME_SIZE)
            # 只要 1 个帧缓冲。QVGA RGB565 一个就是 150 KB，多一个就少 150 KB 给 JPEG 编码。
            try:
                sensor.set_framebuffers(1)
            except Exception:
                pass
            sensor.ioctl(sensor.IOCTL_SET_READOUT_WINDOW, READOUT_ROI)
            sensor.set_windowing(BLOB_ROI)
            sensor.set_auto_gain(False, gain_db=20)
            sensor.set_auto_whitebal(False)
            sensor.set_auto_exposure(False, exposure_us=EXPOSURE_US)

            time.sleep_ms(200)
            sensor.skip_frames(time=SKIP_FRAMES_MS)

            print("[DEBUG] sensor init OK, attempt", attempt + 1)
            return
        except Exception as e:
            print("[DEBUG] sensor init fail, attempt", attempt + 1, ":", e)
            time.sleep_ms(500)

    raise OSError("sensor init failed after 3 attempts")


def find_max_blob(img, roi):
    max_blob = BlobData()
    cnt = 0
    found_flag = 0

    if roi == INIT_ROI:
        # 脱锁全图重搜用 y_stride=2 加速；锁定后小 ROI 保持默认 y_stride=1 保证质心精度
        blobs = img.find_blobs([THRESHOLDS1[0]], roi=roi, x_stride=2, y_stride=2)
    else:
        blobs = img.find_blobs([THRESHOLDS1[0]], roi=roi)

    for blob in blobs:
        rect = blob.rect

        if cnt == 0:
            max_blob.x, max_blob.y, max_blob.w, max_blob.h = rect
            cnt += 1

        if cnt > 0:
            c_blob = BlobData(*rect)
            if c_blob.area() > max_blob.area():
                max_blob = c_blob

        found_flag = 1

    return found_flag, max_blob


def build_found_roi(blob):
    x1 = max(BLOB_ROI[0], blob.x - FOUND_RANGE_X)
    y1 = max(BLOB_ROI[1], blob.y - FOUND_RANGE_Y)
    x2 = min(BLOB_ROI[0] + BLOB_ROI[2],
             blob.x + blob.w + FOUND_RANGE_X)
    y2 = min(BLOB_ROI[1] + BLOB_ROI[3],
             blob.y + blob.h + FOUND_RANGE_Y)
    return (
        x1, y1, x2 - x1, y2 - y1
    )


# =========================
# 显示
# =========================
def draw_overlay(img, blob, found_flag, cur_roi, fps, t_ms,
                 link, mode_value, state, flags,
                 att_p, att_y, att_r,
                 gx, gy, gz,
                 op, oy, or_,
                 file_name, rx_frames):

    if OVERLAY_LEVEL <= 0:
        return

    # 飞行态（LAUNCHED..DESCENT）且精简模式：只画目标红框、跳过所有文字格式化与绘制，
    # 省约 2~3 ms/帧并减少堆分配；池化后文字本就模糊，完整数据全在遥测 CSV 里。
    if OVERLAY_LEVEL < 2 and (STATE_LAUNCHED <= state <= STATE_DESCENT):
        if found_flag == 1:
            img.draw_rectangle((blob.x, blob.y, blob.w, blob.h),
                               color=(255, 0, 0))
        return

    if found_flag == 1:
        # 精简模式多占一行（OP/OY），识别框提示相应下移
        found_y = 26 if OVERLAY_LEVEL < 2 else 18
        img.draw_rectangle((blob.x, blob.y, blob.w, blob.h),
                           color=(255, 0, 0))
        img.draw_string((2, found_y),
                        "Found! X=%d Y=%d" % (blob.cx(), blob.cy()),
                        color=(0, 255, 0), scale=1)

    if OVERLAY_LEVEL < 2:
        # 精简模式：姿态角 + 控制输出 + 状态，不显示 FPS（帧率看遥测 CSV）
        if link:
            img.draw_string((2, 2),
                            "P:%.1f Y:%.1f R:%.1f" % (att_p, att_y, att_r),
                            color=(255, 255, 0), scale=1)
            if flags & F_OUTPUT_VALID:
                img.draw_string((2, 10), "OP:%.1f OY:%.1f" % (op, oy),
                                color=(255, 255, 0), scale=1)
            else:
                img.draw_string((2, 10), "OP:-- OY:--",
                                color=(255, 255, 0), scale=1)
            # 帧率画进叠加层：叠加层会被烧进录像帧里，所以录完直接看视频
            # 就能知道当时的实际主循环帧率，不用另外接串口读。
            state_txt = "M:%s S:%s %.0ffps" % (mode_name(mode_value),
                                               state_name(state), fps)
            # 有 SD 同步失败时追加「E录像次数/日志次数」，正常时不占位
            if record_sync_err or telem_log_sync_err:
                state_txt += " E%d/%d" % (record_sync_err, telem_log_sync_err)
            img.draw_string((2, 18), state_txt,
                            color=(255, 255, 0), scale=1)
        else:
            img.draw_string((2, 2), "P:-- Y:-- R:--",
                            color=(255, 255, 0), scale=1)
            img.draw_string((2, 10), "OP:-- OY:--",
                            color=(255, 255, 0), scale=1)
            img.draw_string((2, 18), "M:%s S:--" % mode_name(mode_value),
                            color=(255, 255, 0), scale=1)
        return

    img.draw_string((2, 2), "FPS:%.1f" % fps, color=(255, 0, 0), scale=1)
    img.draw_string((2, 10), "t=%d ms T:%d" % (t_ms, rx_frames),
                    color=(255, 255, 0), scale=1)

    if link:
        img.draw_string((2, 26),
                        "P:%.1f Y:%.1f R:%.1f" % (att_p, att_y, att_r),
                        color=(255, 255, 0), scale=1)
        img.draw_string((2, 34),
                        "GX:%.1f GY:%.1f GZ:%.1f" % (gx, gy, gz),
                        color=(255, 255, 0), scale=1)
        if flags & F_OUTPUT_VALID:
            img.draw_string((2, 42),
                            "OP:%.1f OY:%.1f OR:%.1f" % (op, oy, or_),
                            color=(255, 255, 0), scale=1)
        else:
            img.draw_string((2, 42), "OP:-- OY:-- OR:--",
                            color=(255, 255, 0), scale=1)
        img.draw_string((2, 50),
                        "M:%s S:%s L:1 V:%d"
                        % (mode_name(mode_value), state_name(state),
                           1 if (flags & F_LINK_VALID) else 0),
                        color=(255, 255, 0), scale=1)
    else:
        img.draw_string((2, 26), "P:-- Y:-- R:--",
                        color=(255, 255, 0), scale=1)
        img.draw_string((2, 34), "GX:-- GY:-- GZ:--",
                        color=(255, 255, 0), scale=1)
        img.draw_string((2, 42), "OP:-- OY:-- OR:--",
                        color=(255, 255, 0), scale=1)
        img.draw_string((2, 50),
                        "M:%s S:-- L:0" % mode_name(mode_value),
                        color=(255, 255, 0), scale=1)

    if link:
        img.draw_string((2, 58),
                        "LOS Y:%.1f P:%.1f" % (telem_los_yaw, telem_los_pitch),
                        color=(0, 255, 255), scale=1)
        img.draw_string((2, 66),
                        "S:%.0f %.0f %.0f %.0f"
                        % (telem_servo[0], telem_servo[1],
                           telem_servo[2], telem_servo[3]),
                        color=(0, 255, 255), scale=1)
    else:
        img.draw_string((2, 58), "LOS --", color=(0, 255, 255), scale=1)
        img.draw_string((2, 66), "S:-- -- -- --", color=(0, 255, 255), scale=1)

    if file_name:
        img.draw_string((2, 74), file_name, color=(255, 255, 0), scale=1)

    img.draw_rectangle(cur_roi, color=(0, 0, 255))


# =========================
# 主程序
# =========================
init_sensor()
print("init successful")

try:
    led = sensor.LED("LED_RED")
except Exception:
    led = None

mode = wait_for_handshake()
print("entered main loop, mode =", mode)
telem_buf = bytearray()
telem_idx = 0

record_dir = pick_record_dir() if (RECORD_ENABLE or TELEM_LOG_ENABLE) else None
print("RECORD_DIR =", record_dir)
prepare_record_paths(record_dir)

# 主循环里关闭自动 GC，避免它在任意一帧触发造成 10~30 ms 抖动；
# 改为每 GC_COLLECT_INTERVAL 帧手动收一次。
gc.collect()
gc.disable()

start = time.ticks_ms()
frame_cnt = 0
gc_counter = 0
last_dbg_print = 0
cur_roi = INIT_ROI

try:
    while True:
        poll_telemetry()

        t_ms = time.ticks_diff(time.ticks_ms(), start)

        try:
            img = sensor.snapshot()
        except Exception as e:
            print("[DEBUG] snapshot err:", e)
            time.sleep_ms(10)
            continue

        frame_cnt += 1

        found_flag, max_blob = find_max_blob(img, cur_roi)

        if found_flag == 1:
            cur_roi = build_found_roi(max_blob)
        else:
            cur_roi = INIT_ROI

        if found_flag == 1:
            cx = max_blob.cx()
            cy = max_blob.cy()
            cx_f, cy_f = temporal_median(cx, cy)

            dx = cx_f - GUIDE_CX
            dy = cy_f - GUIDE_CY

            # 下位机模式：pitch 只控 pitch，yaw 只控 yaw
            if mode == MODE_PITCH:
                dx = 0
            elif mode == MODE_YAW:
                dy = 0

            send_target(dx, dy)
            draw_found_flag = 1
        else:
            cx_hist.clear()
            cy_hist.clear()
            send_no_target()
            draw_found_flag = 0

        # 平均帧率，而不是 clock.fps()：后者在 update_recording() 之前调用，
        # 测不到 draw_overlay + 写卡的时间，会显示成「半个循环」的帧率
        # （11.13 实测录像 21 fps，叠加层却显示 100 fps，就是这个原因）。
        # 用 frame_cnt / 累计时间给出从启动到现在的真实平均帧率。
        fps = frame_cnt * 1000.0 / max(1, t_ms)

        # 调试模式：5 Hz 打印一次，避免刷屏拖慢主循环
        if mode == MODE_DEBUG and time.ticks_diff(t_ms, last_dbg_print) >= 200:
            print("LOS Y%.1f P%.1f | S %.0f %.0f %.0f %.0f"
                  % (telem_los_yaw, telem_los_pitch,
                     telem_servo[0], telem_servo[1],
                     telem_servo[2], telem_servo[3]))
            last_dbg_print = t_ms

        draw_overlay(img, max_blob, draw_found_flag, cur_roi, fps, t_ms,
                     telem_link, mode, telem_state, telem_flags,
                     telem_pitch, telem_yaw, telem_roll,
                     telem_gyro_x, telem_gyro_y, telem_gyro_z,
                     telem_out_pitch, telem_out_yaw, telem_out_roll,
                     record_name if recording else None, telem_frames)

        # 录当前帧（在绘制之后，视频里带叠加信息）
        update_recording(img)

        # 飞行态暂停定时 GC，消除飞行中每 20 帧一次的 10~20 ms 卡顿毛刺；
        # update_recording() 里的 JPEG_MIN_FREE_BYTES 仍作低堆兜底，落地后立刻恢复回收。
        in_flight = (STATE_LAUNCHED <= telem_state <= STATE_DESCENT)
        gc_counter += 1
        if (not in_flight) and gc_counter >= GC_COLLECT_INTERVAL:
            gc.enable()
            gc.collect()
            gc.disable()
            gc_counter = 0

except KeyboardInterrupt:
    print("[DEBUG] KeyboardInterrupt")

except MemoryError:
    # 关掉自动 GC 后堆耗尽才会走到这里，说明 GC_COLLECT_INTERVAL 设得太大
    print("[DEBUG] MemoryError: heap exhausted, lower GC_COLLECT_INTERVAL")

finally:
    gc.enable()

    if recording:
        stop_recording("exit")
    stop_telemetry_log()

    if led is not None:
        led.off()

    print("frames:", frame_cnt,
          "tx_skip:", TX_SKIP_COUNT,
          "tx_slow:", TX_SLOW_COUNT)

    if record_path:
        print("record:", record_path)
    if telem_log_path:
        print("telemetry log:", telem_log_path)
