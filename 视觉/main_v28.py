# main.py v28 -- 只做两件事：十字横穿、九宫格入口
# 与 v27 相比删掉全部循迹/拐点/岔口逻辑：主控只把 e/conf 当参考，真正用到的是 ev。
#
# 事件定义（与固件约定）：
#   ev=0  正常（无事件）
#   ev=4  有一条线段以任意角度横穿当前正在循迹的原线段，且原线段在横线之后
#         继续向前延伸 -> 横线在视野内时每帧都发 4，固件据此冻结 PID、仅编码器保直
#   ev=7  九宫格入口：横线前方没有原线段的延续（线像撞到墙/T 口）-> 固件停 200 ms
#         后进入九宫格 BFS
#
# 帧格式不变（10 字节）：
#   AA 55 | e_lo e_hi | conf | ev | ang | dir | seq | xor
#   xor = AA^55^e_lo^e_hi^conf^ev^ang^dir^seq
#
# 说明：本文件是纯视觉判定，阈值都在下面常量里；没有相机联调时不要改判定顺序，
# 只调 CROSS_MIN_PX / EDGE_ROWS / GRID_COOLDOWN_MS 三个量。
import sensor, image, time

from machine import UART

try:
    from pyb import LED as _PBLED
    _HEART = _PBLED(3)
    for _i in range(3):
        _HEART.on(); time.sleep_ms(80); _HEART.off(); time.sleep_ms(120)
    time.sleep_ms(300)
except Exception:
    _HEART = None

VERSION = "V28A"

EXP_US = 10000
GAIN_DB = 20
THR = 100                 # 白线灰度阈值（255 满白）
CROSS_MIN_PX = 60         # 横线块最少像素
EDGE_ROWS = 3             # 横线两侧各需找到几行白（>=3 认为“线继续”）
GRID_COOLDOWN_MS = 1500   # 九宫格入口事件冷却，防止进格过程反复触发

# ROI：近端=正在循的线；远端/中段=可能横穿过来的线
ROI_NEAR = (0, 150, 320, 70)
ROI_MID  = (0, 70, 320, 80)    # y70..150: 不压近端循迹线
ROI_FAR  = (0, 10, 320, 60)    # 远处横线（近顶边时不做“上方延续”判定）

uart = UART(3, 115200, timeout_char=2)
FRAME_N = 30


def _val(o, n):
    # OpenMV 5.0.1: blob 字段是值；旧固件是方法
    v = getattr(o, n)
    return v() if callable(v) else v


def _px(img, x, y):
    # OpenMV 5.0.1: get_pixel 收元组；旧固件收两个 int
    try:
        return img.get_pixel((x, y))
    except Exception:
        return img.get_pixel(x, y)


def cam_init():
    for _k in range(6):
        try:
            sensor.reset()
            sensor.set_pixformat(sensor.GRAYSCALE)
            sensor.set_framesize(sensor.QVGA)
            ok = 0
            for _i in range(15):
                try:
                    sensor.snapshot()
                    ok = 1
                    break
                except Exception:
                    time.sleep_ms(200)
            if not ok:
                continue
            sensor.set_auto_exposure(False, exposure_us=EXP_US)
            sensor.set_auto_gain(False, gain_db=GAIN_DB)
            return True
        except Exception:
            time.sleep_ms(300)
    return False


def blobs(img, roi, merge=True):
    try:
        return img.find_blobs([(THR, 255)], roi=roi, pixels_threshold=CROSS_MIN_PX,
                              area_threshold=CROSS_MIN_PX, merge=merge)
    except Exception:
        return []


def pick_line(img, last_cx):
    # 近端线：离上帧最近的那块；没有就退回最大块
    best = None
    for b in blobs(img, ROI_NEAR):
        cx = _val(b, 'cx')
        d = abs(cx - last_cx)
        sc = d - _val(b, 'pixels') * 0.02
        if best is None or sc < best[0]:
            best = (sc, b)
    if best is not None:
        return best[1]
    allb = blobs(img, ROI_NEAR)
    if not allb:
        return None
    b = allb[0]
    for x in allb:
        if _val(x, 'pixels') > _val(b, 'pixels'):
            b = x
    return b


def white_rows(img, cx, y0, y1, want, half=12):
    # 在 x=cx±half 的带内数白色行（斜线过带时仍能采到）；want 行数达到就提前返回
    cnt = 0
    y0 = max(0, int(y0)); y1 = min(239, int(y1))
    for y in range(y0, y1 + 1, 3):
        hit = False
        for dx in range(-half, half + 1, 4):
            x = int(cx) + dx
            if 0 <= x < 320 and _px(img, x, y) >= THR:
                hit = True
                break
        if hit:
            cnt += 1
            if cnt >= want:
                return cnt
    return cnt


def is_transversal(b, cx, max_off, roi_y, roi_h):
    # 横穿候选：足够扁（横向）或明显斜（30..70 度），并且 x 范围跨过 cx。
    # 关键：排除竖直的循迹线自身（OpenMV 里竖线 rotation ≈ ±90 度）。
    w = float(_val(b, 'w')); h = float(_val(b, 'h'))
    cy = _val(b, 'cy')
    if cy < (roi_y + 4) or cy > (roi_y + roi_h - 4):
        return False
    if w < 40.0 or min(w, h) < 4.0:
        return False
    try:
        rot = abs(float(_val(b, 'rotation')) * 57.29578)
    except Exception:
        rot = 0.0
    if rot > 60.0:
        return False                      # 接近竖直 = 循迹线自己
    if h > 0.75 * w:
        return False                      # 横杠必须明显比它窄
    flat = (w >= 1.5 * max(1.0, h))
    slanted = (rot >= 25.0)
    if not (flat or slanted):
        return False
    span = max(w, h) * 0.5
    bx = _val(b, 'cx')
    return (bx - span) <= (cx + max_off) and (bx + span) >= (cx - max_off)


print("MAIN_%s START" % VERSION)

last_cx = 160.0
seq = 0
ev4_n = 0
ev7_n = 0
last_ev7_ms = -GRID_COOLDOWN_MS


try:
    _now_fn = time.ticks_ms
except Exception:
    try:
        from pyb import millis as _now_fn
    except Exception:
        import pyb
        _now_fn = getattr(pyb, 'millis', None)


def now_ms():
    try:
        return _now_fn()
    except Exception:
        return 0


if not cam_init():
    print("CAM INIT FAILED")

while True:
    try:
        img = sensor.snapshot()
    except Exception:
        time.sleep_ms(50)
        cam_init()
        continue

    ev = 0
    conf = 0
    try:
        bN = pick_line(img, last_cx)
    except Exception:
        bN = None
    if bN is not None:
        try:
            cx = _val(bN, 'cx')
            last_cx = 0.6 * last_cx + 0.4 * cx
            conf = 1 if _val(bN, 'pixels') >= 200 else 0
        except Exception:
            cx = last_cx
            ev = 2
    else:
        cx = last_cx
        ev = 2                        # no line in near band: tell firmware to distrust e

    # ---- 横穿检测：近端线 + 中段/远端有一条跨越它的横线 ----
    cross = False
    extends = False
    try:
        for roi in (ROI_MID, ROI_FAR):
            for b in blobs(img, roi, merge=False):
                if not is_transversal(b, cx, 26, roi[1], roi[3]):
                    continue
                bh = _val(b, 'h'); by = _val(b, 'cy') - bh * 0.5
                up = white_rows(img, cx, by - 30, by - 8, EDGE_ROWS)      # 横线上方还有线
                dn = white_rows(img, cx, by + bh + 8, by + bh + 34, EDGE_ROWS)  # 下方还有线
                up_ok = (up >= EDGE_ROWS) if by >= 40 else True   # 横线已近顶边则不要求上方
                if up_ok and dn >= EDGE_ROWS:
                    cross = True
                    extends = True
                    break
                if dn >= EDGE_ROWS and up < EDGE_ROWS and by >= 40:
                    # 只有下方延续：线在这里“撞墙” -> 九宫格入口候选
                    cross = True
                    extends = False
                    break
            if cross:
                break

    except Exception:
        cross = False
        extends = False
    if cross and extends:
        ev4_n = min(ev4_n + 1, 5)
        ev7_n = 0
        if ev4_n >= 2:                    # 两帧一致，单帧白块不算
            ev = 4
    elif cross and not extends:
        ev4_n = 0
        ev7_n = min(ev7_n + 1, 5)
        if ev7_n >= 3 and (now_ms() - last_ev7_ms) >= GRID_COOLDOWN_MS:
            ev = 7
            last_ev7_ms = now_ms()
            ev7_n = 0
    else:
        ev4_n = 0
        ev7_n = 0

    seq = (seq + 1) & 0xFF
    e = int((cx - 160.0) * 10.0)
    if e > 1600:
        e = 1600
    if e < -1600:
        e = -1600

    body = [e & 0xFF, (e >> 8) & 0xFF, conf, ev, 0, 0, seq]
    x = 0xAA ^ 0x55
    for v in body:
        x ^= v
    uart.write(bytes([0xAA, 0x55] + body + [x & 0xFF]))

    if seq % FRAME_N == 0:
        if _HEART is not None:
            try:
                _HEART.toggle()
            except Exception:
                pass
        print("v28 ev=%d conf=%d cx=%d" % (ev, conf, int(cx)))
