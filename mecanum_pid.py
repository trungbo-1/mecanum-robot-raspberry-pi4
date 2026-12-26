import os, sys, signal, csv, cv2, time, math, statistics
import multiprocessing as mp
import threading
import RPi.GPIO as GPIO
from datetime import datetime
from picamera2 import Picamera2
from collections import deque
# doc phim dang giu, can cai: sudo apt install python3-xlib
try:
    from Xlib import display as xdisplay, XK
    xdisp = xdisplay.Display()
    KEYCODES = {k: xdisp.keysym_to_keycode(XK.string_to_keysym(k)) for k in "wasdqe"}
except Exception as e:
    xdisp = None
    print("Khong doc duoc phim bang Xlib, dung cach cu:", e)
def read_held_keys():
    # lay ra may phim wasdqe dang de tay
    km = xdisp.query_keymap()
    return {k for k, c in KEYCODES.items() if km[c // 8] & (1 << (c % 8))}
GPIO.setmode(GPIO.BCM)
GPIO.setwarnings(False)
cv2.setNumThreads(2)            # de 2 luong thoi, khong thi tracker an het CPU, sieu am bi loi
# chan noi day (EN, IN1, IN2)
motors = {"FL": (18, 17, 27), "FR": (12, 5, 6), "RL": (24, 22, 23), "RR": (13, 20, 21)}
TRIG, ECHO = 16, 26
# ----- khoang cach -----
TARGET_DISTANCE_CM = 40.0                      # muon xe cach vat 40cm
DISTANCE_START_FORWARD, DISTANCE_START_BACKWARD = 43.0, 37.0   # trong 37-43 thi dung yen
BRAKE_LEAD_FORWARD_CM = BRAKE_LEAD_BACKWARD_CM = 4.5           # tha som vi xe con troi them
APPROACH_SLOW_ZONE_CM, APPROACH_MIN_PWM = 25.0, 45.0           # doan giam toc khi gan toi
# ----- mat vat -----
OBSTACLE_STOP_CM = 12.0        # gan hon 12cm la dung luon
LOST_CRUISE_PWM = 46.0         # mat vat thi bo cham thoi
LOST_CRUISE_MAX_SEC = 2.0      # sau 2s ma chua thay thi dung
LOST_UNLOCK_SEC = 6.0          # qua 6s thi bo khoa, khoanh lai
LOST_SEARCH_SEC, LOST_SEARCH_CMD = 0.7, 0.20   # vat lech ben nao thi truot ben do tim
# ----- PWM -----
MIN_PWM, MAX_PWM = 45, 56
DISTANCE_MIN_PWM, DISTANCE_MAX_PWM = 45, 56
DISTANCE_RAMP_UP_STEP, DISTANCE_RAMP_DOWN_STEP = 1.8, 2.0
PWM_FREQ = 500
KICK_PWM, KICK_SEC = 55.0, 0.05                 # day manh 1 ti luc dau cho banh chiu quay
WHEEL_GAIN = {"FL": 1.00, "FR": 1.00, "RL": 1.00, "RR": 1.00}   # xe di lech thi chinh o day
ROTATE_RATIO = 0.0             # 0 = tat. thu 0.3 neu muon vua truot vua xoay (nguoc chieu thi de so am)
# truot ngang nang hon di thang nen de PWM cao hon
STRAFE_MIN_PWM, STRAFE_MAX_PWM = 54, 59          # banh khong nhuc nhich thi tang len
STRAFE_KICK_PWM, STRAFE_KICK_SEC = 65.0, 0.04    # kick rieng cho truot, SEC = 0 la tat
MANUAL_STRAFE_BOOST = 1.0                        # he so truot khi lai tay
MIX_LIMIT = 100.0                                 # PWM toi da 1 banh
# ----- can giua -----
CENTER_BY_ROTATE = False       # True thi xoay de can vat, False thi truot ngang
ROTATE_PWM = 50
ROTATE_ON_SEC, ROTATE_PERIOD_SEC = 0.06, 0.20   # xoay nhip nhip: 0.06s quay, con lai phanh
ROTATE_SIGN = 1                # xoay nguoc huong vat thi doi thanh -1
CENTER_DEAD, SOFT_CENTER_LIMIT = 75, 130        # lech duoi 75px coi nhu giua
STRAFE_MAX_CMD = 0.36
LOST_GRACE_FRAMES = 15         # mat vai frame thi van doan vi tri
# loc khung: tranh tracker nhay sang cai khac
MAX_JUMP_PX, MAX_SIZE_DRIFT, MIN_HIST_CORR = 135.0, 0.40, 0.35
# phong them bang camera (khung to len nhanh = vat dang gan)
CAMERA_STOP_DIST_CM, CAMERA_RESUME_DIST_CM = 18.0, 22.0
CAMERA_STOP_RATE, CAMERA_RESUME_RATE = 4.00, 1.50
# he so PID (chinh bang cach chay thu)
KP_X, KI_X, KD_X = 0.0020, 0.0, 0.00024
KP_D, KI_D, KD_D = 0.13, 0.001, 0.16
# ----- lai tay -----
MANUAL_PWM_MIN, MANUAL_PWM_MAX = 50, 100
MANUAL_PWM_STEP = 5                             # bam + / - moi lan 5
MANUAL_PWM_START = 80
MANUAL_HOLD_SEC = 0.30                          # chi dung khi khong co Xlib
MANUAL_ACCEL = 5.0                              # 0.2s thi len het toc
MANUAL_MIN_RUN = 45                             # duoi 45 dong co khong quay
MANUAL_ROT_RATIO = 0.8                          # xoay cho cham lai chut
# ----- linh tinh -----
FRAME_W, FRAME_H = 640, 480
TRACK_SCALE = 0.5              # thu nho anh 1 nua cho tracker chay nhanh
MIN_ROI_PX = 24
WATCHDOG_SEC = 0.40            # treo qua 0.4s thi tat motor
ULTRA_PERIOD = 0.1             # nghi giua 2 lan do
DISTANCE_STALE_SEC = 1.0       # 1s khong co so moi thi coi nhu mat sieu am
# ===== sieu am (cho chay rieng 1 process, giong file test) =====
def busy_wait_us(us):
    end = time.perf_counter() + us * 1e-6
    while time.perf_counter() < end:
        pass
def read_distance():
    GPIO.output(TRIG, 0)
    busy_wait_us(5)
    GPIO.output(TRIG, 1)
    busy_wait_us(12)
    GPIO.output(TRIG, 0)
    # doi echo len, lau qua 30ms thi bo
    timeout = time.monotonic() + 0.03
    while GPIO.input(ECHO) == 0:
        if time.monotonic() > timeout:
            return None
    start = time.monotonic()
    timeout = start + 0.03
    while GPIO.input(ECHO) == 1:
        if time.monotonic() > timeout:
            return None
    distance = (time.monotonic() - start) * 17150
    return distance if 3 <= distance <= 350 else None
def ultrasonic_process(dist_val, seq_val, stop_evt, parent_pid):
    # process con phai tu setup chan
    GPIO.setmode(GPIO.BCM)
    GPIO.setup(TRIG, GPIO.OUT)
    GPIO.setup(ECHO, GPIO.IN)
    GPIO.output(TRIG, 0)
    time.sleep(0.5)
    try:
        while not stop_evt.is_set() and os.getppid() == parent_pid:
            d = read_distance()
            dist_val.value = d if d is not None else -1.0
            with seq_val.get_lock():
                seq_val.value += 1
            time.sleep(ULTRA_PERIOD)
    except KeyboardInterrupt:
        pass
    finally:
        GPIO.cleanup([TRIG, ECHO])
# phai chay cai nay truoc PWM voi camera
ctx = mp.get_context("fork")
ultra_dist = ctx.Value('d', -1.0)
ultra_seq = ctx.Value('i', 0)
ultra_stop = ctx.Event()
ultra_proc = ctx.Process(target=ultrasonic_process, args=(ultra_dist, ultra_seq, ultra_stop, os.getpid()), daemon=True)
ultra_proc.start()
for sig in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(sig, lambda *_: sys.exit(0))
# khoi tao chan + PWM
pwms = {}
for name, (en, a, b) in motors.items():
    for pin in (en, a, b):
        GPIO.setup(pin, GPIO.OUT)
    pwms[name] = GPIO.PWM(en, PWM_FREQ)
    pwms[name].start(0)
# ===== PID =====
class PID:
    def __init__(self, kp, ki, kd, out_min, out_max, i_limit=8.0, i_zone=6.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_min, self.out_max = out_min, out_max
        self.i_limit, self.i_zone = i_limit, i_zone
        self.reset()
    def reset(self):
        self.integral = self.prev_deriv = 0.0
        self.prev_error = self.prev_time = None
    def decay_integral(self, factor=0.5):
        self.integral *= factor
    def update(self, error, now, allow_integral=True):
        clip = lambda v: max(self.out_min, min(self.out_max, v))
        # lan dau chua co sai so cu nen chi tinh P
        if self.prev_time is None or self.prev_error is None:
            self.prev_time, self.prev_error = now, error
            return clip(self.kp * error)
        dt = now - self.prev_time
        if dt <= 1e-4:
            dt = 0.03
        dt = min(dt, 0.25)
        # chi cong I khi gan toi dich, xa thi giam dan (tranh bi don)
        if allow_integral and abs(error) <= self.i_zone:
            self.integral = max(-self.i_limit, min(self.i_limit, self.integral + error * dt))
        else:
            self.integral *= 0.6
        raw_deriv = (error - self.prev_error) / dt
        self.prev_deriv = 0.65 * raw_deriv + 0.35 * self.prev_deriv   # loc D cho do giat
        out = self.kp * error + self.ki * self.integral + self.kd * self.prev_deriv
        self.prev_error, self.prev_time = error, now
        return clip(out)
# ===== dong co =====
kick_until = 0.0
strafe_was_on = False
strafe_kick_until = 0.0
def compute_approach_forward_pwm(dist_cm, pid_out_d):
    # cang gan thi cang chay cham
    pid_pwm = max(DISTANCE_MIN_PWM, min(DISTANCE_MAX_PWM, abs(pid_out_d)))
    excess = max(0.0, dist_cm - (DISTANCE_START_FORWARD + BRAKE_LEAD_FORWARD_CM))
    if excess >= APPROACH_SLOW_ZONE_CM:
        return pid_pwm
    ratio = excess / max(1e-3, APPROACH_SLOW_ZONE_CM)
    target = APPROACH_MIN_PWM + (ratio ** 1.35) * (pid_pwm - APPROACH_MIN_PWM)
    return max(APPROACH_MIN_PWM, min(pid_pwm, target))
def step_duty(current_duty, target_duty, now):
    # tang giam tu tu, dang dung yen thi kick truoc
    global kick_until
    if target_duty <= 0:
        return 0.0
    if current_duty <= 0:
        kick_until = now + KICK_SEC
        return KICK_PWM
    if now < kick_until:
        return KICK_PWM
    if target_duty > current_duty:
        return min(target_duty, current_duty + DISTANCE_RAMP_UP_STEP)
    return max(target_duty, current_duty - DISTANCE_RAMP_DOWN_STEP)
def stop():
    global strafe_was_on
    strafe_was_on = False
    for name, (en, a, b) in motors.items():
        GPIO.output(a, 0)
        GPIO.output(b, 0)
        pwms[name].ChangeDutyCycle(0)
def brake():
    # ham dong co: IN1 = IN2 = 0, EN = 100% (L298N), khac stop() la khong bi troi
    global strafe_was_on
    strafe_was_on = False
    for name, (en, a, b) in motors.items():
        GPIO.output(a, 0)
        GPIO.output(b, 0)
        pwms[name].ChangeDutyCycle(100)
def to_pwm(v):
    dead = 0.025
    if abs(v) < dead:
        return 0
    duty = MIN_PWM + (abs(v) - dead) / (1.0 - dead) * (MAX_PWM - MIN_PWM)
    return math.copysign(min(MAX_PWM, duty), v)
def to_strafe_pwm(v):
    # doi lenh truot cua PID sang PWM
    dead = 0.025
    if abs(v) < dead:
        return 0
    r = min(1.0, (abs(v) - dead) / (STRAFE_MAX_CMD - dead))
    return math.copysign(STRAFE_MIN_PWM + r * (STRAFE_MAX_PWM - STRAFE_MIN_PWM), v)
def drive_mix(fwd, strafe, rot):
    global strafe_was_on, strafe_kick_until
    # quy uoc: fwd + la tien, strafe + la sang phai, rot + la xoay phai
    t_now = time.monotonic()
    if strafe != 0:
        # moi bat dau truot thi kick 1 phat
        if not strafe_was_on:
            strafe_kick_until = t_now + STRAFE_KICK_SEC
        strafe_was_on = True
        if t_now < strafe_kick_until:
            strafe = math.copysign(max(abs(strafe), STRAFE_KICK_PWM), strafe)
    else:
        strafe_was_on = False
    # tron lenh cho 4 banh mecanum
    cmds = {"FL": fwd + strafe + rot, "FR": fwd - strafe - rot,
            "RL": fwd - strafe + rot, "RR": fwd + strafe - rot}
    # co banh vuot 100 thi chia deu lai ca 4
    peak = max(abs(c) for c in cmds.values())
    if peak > MIX_LIMIT:
        cmds = {n: c * MIX_LIMIT / peak for n, c in cmds.items()}
    for name, cmd in cmds.items():
        en, a, b = motors[name]
        cmd = max(-100.0, min(100.0, cmd * WHEEL_GAIN[name]))
        if abs(cmd) < 1.0:
            GPIO.output(a, 0)
            GPIO.output(b, 0)
            pwms[name].ChangeDutyCycle(0)
        else:
            GPIO.output(a, cmd > 0)
            GPIO.output(b, cmd < 0)
            pwms[name].ChangeDutyCycle(abs(cmd))
def ramp(cur, target, dt):
    if target == 0:
        return 0.0              # tha phim la dung luon
    if cur * target < 0:
        cur = 0.0               # dao chieu thi tinh lai tu 0
    step = MANUAL_ACCEL * dt
    if cur < target:
        return min(target, cur + step)
    return max(target, cur - step)
def man_pwm(c, speed):
    # c trong khoang -1..1, nhan voi toc do ra PWM
    v = c * speed
    if abs(v) < 1.0:
        return 0.0
    return math.copysign(max(abs(v), MANUAL_MIN_RUN), v)
def drive_strafe(value):
    if CENTER_BY_ROTATE:
        if to_strafe_pwm(value) != 0 and time.monotonic() % ROTATE_PERIOD_SEC < ROTATE_ON_SEC:
            drive_mix(0.0, 0.0, math.copysign(ROTATE_PWM, value) * ROTATE_SIGN)
        else:
            brake()       # dung 1 chut cho camera kip nhin
        return
    drive_mix(0.0, to_strafe_pwm(value), to_pwm(value * ROTATE_RATIO) if ROTATE_RATIO else 0)
def drive_distance_and_strafe(direction, dist_duty, strafe_val):
    if direction == 0 or dist_duty <= 0:
        stop()
        return
    s_pwm = to_strafe_pwm(strafe_val)
    r_pwm = to_pwm(strafe_val * ROTATE_RATIO) if (ROTATE_RATIO and s_pwm != 0) else 0
    d_pwm = dist_duty
    # vua tien vua truot thi bot tien lai
    if s_pwm != 0 and dist_duty <= DISTANCE_MAX_PWM:
        scale = min(1.0, (DISTANCE_MAX_PWM - abs(s_pwm) * 0.35) / max(dist_duty, 1e-3))
        d_pwm = max(DISTANCE_MIN_PWM, dist_duty * scale)
    drive_mix(direction * d_pwm, s_pwm, r_pwm)
def drive_distance(direction, duty):
    drive_distance_and_strafe(direction, duty, 0.0)
running = True
# watchdog: phong khi vong lap bi treo ma xe van chay
last_loop_time = time.monotonic()
wd_tripped = False
def watchdog_worker():
    global wd_tripped
    while running:
        if time.monotonic() - last_loop_time > WATCHDOG_SEC:
            if not wd_tripped:
                stop()
                wd_tripped = True
        else:
            wd_tripped = False
        time.sleep(0.05)
# ===== tracker + xu ly anh =====
def make_tracker():
    # tuy ban opencv ma CSRT nam o cho khac nhau
    return cv2.legacy.TrackerCSRT_create() if hasattr(cv2, "legacy") else cv2.TrackerCSRT_create()
def compute_hsv_hist(bgr_frame, box):
    # lay histogram mau cua vung trong khung
    bx, by, bw, bh = map(int, box)
    x1, y1 = max(0, bx), max(0, by)
    x2, y2 = min(FRAME_W, bx + bw), min(FRAME_H, by + bh)
    if (x2 - x1) < 8 or (y2 - y1) < 8:
        return None
    hsv = cv2.cvtColor(bgr_frame[y1:y2, x1:x2], cv2.COLOR_BGR2HSV)
    hist = cv2.calcHist([hsv], [0, 1], None, [24, 24], [0, 180, 0, 256])
    cv2.normalize(hist, hist, 0, 1, cv2.NORM_MINMAX)
    return hist
def clamp_box_to_frame(bx, by, bw, bh):
    bw, bh = max(12, min(bw, FRAME_W)), max(12, min(bh, FRAME_H))
    bx = max(-bw // 2, min(bx, FRAME_W - bw // 2))
    by = max(-bh // 2, min(by, FRAME_H - bh // 2))
    return int(bx), int(by), int(bw), int(bh)
def is_plausible_box(bx, by, bw, bh, ref_center, stable_w, stable_h, lost_cnt, frame, ref_hist):
    # xem khung moi co tin duoc khong (nhieu khi tracker bat nham)
    if bw < 8 or bh < 8 or (bx + bw) < 15 or bx > (FRAME_W - 15):
        return False
    # 1. nhay xa qua
    if ref_center is not None:
        jump = math.hypot(bx + bw / 2.0 - ref_center[0], by + bh / 2.0 - ref_center[1])
        if jump > MAX_JUMP_PX + lost_cnt * 20.0:
            return False
    # 2. to nho bat thuong
    if stable_w and stable_h:
        if abs(bw - stable_w) / stable_w > MAX_SIZE_DRIFT or abs(bh - stable_h) / stable_h > MAX_SIZE_DRIFT:
            return False
    # 3. mau khac qua
    if ref_hist is not None:
        cur = compute_hsv_hist(frame, (bx, by, bw, bh))
        if cur is None or cv2.compareHist(ref_hist, cur, cv2.HISTCMP_CORREL) < MIN_HIST_CORR:
            return False
    return True
def hud(img, lines):
    # in chu len hinh, moi dong cach 30px
    for i, (text, color) in enumerate(lines, 1):
        cv2.putText(img, text, (10, 30 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
def fnum(v, fmt="%.1f"):
    return (fmt % v) if v is not None else "---"
# ===== camera =====
cam = Picamera2()
try:
    # queue=False de lay anh moi nhat, do bi tre
    cam.configure(cam.create_preview_configuration(main={"size": (FRAME_W, FRAME_H)}, queue=False))
except Exception:
    cam.configure(cam.create_preview_configuration(main={"size": (FRAME_W, FRAME_H)}))
cam.start()
time.sleep(1)
pid_x = PID(KP_X, KI_X, KD_X, -STRAFE_MAX_CMD, STRAFE_MAX_CMD, i_limit=40.0, i_zone=120.0)
pid_d = PID(KP_D, KI_D, KD_D, -DISTANCE_MAX_PWM, DISTANCE_MAX_PWM, i_limit=6.0, i_zone=6.0)
# ----- bien trang thai -----
tracker = None
locked = drawing = paused = False
manual_mode = False
manual_speed = MANUAL_PWM_START
key_time = {}                  # thoi diem bam phim gan nhat
man_f = man_s = man_r = 0.0    # tien/lui, truot, xoay (-1..1)
start_x = start_y = end_x = end_y = 0
roi = ref_hist = None
centers = deque(maxlen=2)
distances = deque(maxlen=3)
box_heights = deque(maxlen=5)
box_widths = deque(maxlen=5)
filtered_distance = None
last_distance_time = 0.0
last_seq = ultra_fail_count = spike_reject_count = near_drop_count = 0
reference_box_h = reference_dist = previous_box_h = est_cam_dist = None
previous_box_time = 0
box_ratio, box_growth_rate = 1.0, 0.0
camera_block = False
last_good_box = prev_center = lost_start = None
vel_x = vel_y = 0.0
lost_frames = 0
last_move_dir = 0
current_distance_duty = strafe_cmd = error_x = fps = 0.0
status = "CHON VAT"
stop_message = None
def reset_camera_size():
    global reference_box_h, reference_dist, previous_box_h, previous_box_time
    global box_ratio, box_growth_rate, est_cam_dist, camera_block
    reference_box_h = reference_dist = previous_box_h = est_cam_dist = None
    previous_box_time = 0
    box_ratio, box_growth_rate = 1.0, 0.0
    camera_block = False
    box_heights.clear()
    box_widths.clear()
def reset_distance():
    global filtered_distance, last_distance_time, current_distance_duty
    global spike_reject_count, near_drop_count, last_move_dir, kick_until
    distances.clear()
    filtered_distance = None
    last_distance_time = 0.0
    current_distance_duty = 0.0
    spike_reject_count = near_drop_count = last_move_dir = 0
    kick_until = 0.0
    pid_d.reset()
def reset_tracking_state():
    global last_good_box, prev_center, vel_x, vel_y, lost_frames, ref_hist, lost_start
    last_good_box = prev_center = lost_start = ref_hist = None
    vel_x = vel_y = 0.0
    lost_frames = 0
    centers.clear()
def unlock_all(message=None):
    # bo khoa, dung xe, ve lai buoc chon vat
    global tracker, locked, roi, drawing, stop_message, strafe_cmd
    stop()
    tracker, locked, roi, drawing = None, False, None, False
    stop_message, strafe_cmd = message, 0.0
    reset_tracking_state()
    reset_camera_size()
    reset_distance()
    pid_x.reset()
    pid_d.reset()
def lock_target(frame):
    global tracker, locked, ref_hist, last_good_box, prev_center, stop_message, paused, strafe_cmd
    stop_message, paused, strafe_cmd = None, False, 0.0
    stop()
    # xoa du lieu cua lan khoa truoc
    reset_tracking_state()
    reset_camera_size()
    reset_distance()
    pid_x.reset()
    pid_d.reset()
    small = cv2.resize(frame, None, fx=TRACK_SCALE, fy=TRACK_SCALE, interpolation=cv2.INTER_AREA)
    tracker = make_tracker()
    tracker.init(small, tuple(int(v * TRACK_SCALE) for v in roi))
    ref_hist = compute_hsv_hist(frame, roi)
    locked = True
    last_good_box = tuple(map(int, roi))
    prev_center = (roi[0] + roi[2] / 2.0, roi[1] + roi[3] / 2.0)
def set_manual_mode(on):
    # chuyen qua lai tay / tu dong (phim M)
    global manual_mode, paused, current_distance_duty, man_f, man_s, man_r
    unlock_all(None)
    key_time.clear()
    man_f = man_s = man_r = 0.0
    paused = False
    current_distance_duty = 0.0
    manual_mode = on
    print("CHE DO THU CONG (WASDQE)" if on else "CHE DO TU DONG BAM VAT")
def mouse(event, x, y, flags, param):
    # keo chuot de khoanh vat
    global drawing, start_x, start_y, end_x, end_y, roi, stop_message
    if locked or manual_mode:
        return
    if event == cv2.EVENT_LBUTTONDOWN:
        stop_message, drawing, roi = None, True, None
        start_x = end_x = x
        start_y = end_y = y
    elif event == cv2.EVENT_MOUSEMOVE and drawing:
        end_x, end_y = x, y
    elif event == cv2.EVENT_LBUTTONUP:
        drawing = False
        end_x, end_y = x, y
        w, h = abs(end_x - start_x), abs(end_y - start_y)
        if w >= MIN_ROI_PX and h >= MIN_ROI_PX:
            roi = (min(start_x, end_x), min(start_y, end_y), w, h)
cv2.namedWindow("MECANUM_PID")
cv2.setMouseCallback("MECANUM_PID", mouse)
# ghi log ra csv, sau ve do thi de chinh PID
log_path = os.path.join(os.path.expanduser("~"), "mecanum_log_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")
log_file = open(log_path, "w", newline="")
log_writer = csv.writer(log_file)
log_writer.writerow(["thoi_gian", "lech_x", "truot", "kc_loc", "kc_tho", "pwm", "ti_le_khung", "kc_camera", "fps", "trang_thai"])
log_rows = 0
t0 = time.monotonic()
print("CHUOT: khoanh vat the (toi thieu %dx%d px)" % (MIN_ROI_PX, MIN_ROI_PX))
print("K: khoa vat | L: huy khoa va dung xe | SPACE: tam dung / dung ngay | M: doi che do thu cong | ESC: thoat")
print("THU CONG: W tien, S lui, A truot trai, D truot phai, Q xoay trai, E xoay phai, + / - doi toc do")
print("File log:", log_path)
# bat watchdog
last_loop_time = time.monotonic()
threading.Thread(target=watchdog_worker, daemon=True).start()
prev_loop_time = time.monotonic()
# ===================== VONG LAP CHINH =====================
try:
    while True:
        frame = cv2.flip(cv2.cvtColor(cam.capture_array(), cv2.COLOR_RGB2BGR), 1)
        display = frame.copy()
        now = last_loop_time = time.monotonic()
        # tinh fps
        loop_dt = now - prev_loop_time
        prev_loop_time = now
        if loop_dt > 0:
            fps = 0.9 * fps + 0.1 / loop_dt if fps > 0 else 1.0 / loop_dt
        # --- doc sieu am ---
        raw_distance = None
        if ultra_seq.value != last_seq:
            last_seq = ultra_seq.value
            raw_distance = ultra_dist.value if ultra_dist.value > 0 else None
            ultra_fail_count = 0 if raw_distance else ultra_fail_count + 1
        if raw_distance is not None:
            # so tut dot ngot thi phai thay 2 lan moi tin
            if filtered_distance is not None and raw_distance < filtered_distance - 10.0:
                near_drop_count += 1
            else:
                near_drop_count = 0
            if (filtered_distance is None or abs(raw_distance - filtered_distance) <= 25.0
                    or near_drop_count >= 2 or spike_reject_count >= 2):
                if near_drop_count >= 2 or spike_reject_count >= 2:
                    distances.clear()
                distances.append(raw_distance)
                filtered_distance = statistics.median(distances)     # loc trung vi
                last_distance_time = now
                spike_reject_count = 0
            else:
                spike_reject_count += 1
        distance_valid = filtered_distance is not None and now - last_distance_time <= DISTANCE_STALE_SEC
        if drawing:
            cv2.rectangle(display, (start_x, start_y), (end_x, end_y), (0, 255, 255), 2)
        # ---------------- LAI TAY ----------------
        if manual_mode:
            if xdisp is not None:
                held = read_held_keys()
                act = lambda k: k in held
            else:
                act = lambda k: now - key_time.get(k, -9.0) < MANUAL_HOLD_SEC
            fwd = int(act("w")) - int(act("s"))
            side = int(act("d")) - int(act("a"))
            rot = int(act("e")) - int(act("q"))
            sp = manual_speed
            # truoc mat co vat thi khong cho tien
            blocked = fwd > 0 and distance_valid and filtered_distance <= OBSTACLE_STOP_CM
            if blocked:
                fwd = 0
                man_f = 0.0
            dt_m = min(loop_dt, 0.1)
            man_f = ramp(man_f, fwd, dt_m)
            man_s = ramp(man_s, side, dt_m)
            man_r = ramp(man_r, rot, dt_m)
            f_pwm = man_pwm(man_f, sp)
            s_pwm = man_pwm(man_s, sp * MANUAL_STRAFE_BOOST)
            r_pwm = man_pwm(man_r, sp * MANUAL_ROT_RATIO)
            if f_pwm == 0 and s_pwm == 0 and r_pwm == 0:
                brake()
                status = "CHAN: VAT CAN <= %.0fCM" % OBSTACLE_STOP_CM if blocked else "THU CONG - DUNG"
            else:
                drive_mix(f_pwm, s_pwm, r_pwm)
                # ghep chu trang thai
                parts = []
                if f_pwm:
                    parts.append("TIEN" if f_pwm > 0 else "LUI")
                if s_pwm:
                    parts.append("TRUOT PHAI" if s_pwm > 0 else "TRUOT TRAI")
                if r_pwm:
                    parts.append("XOAY PHAI" if r_pwm > 0 else "XOAY TRAI")
                status = "THU CONG: " + " + ".join(parts)
            hud(display, [
                ("CHE DO: THU CONG (M de doi sang tu dong)", (0, 200, 255)),
                (status, (0, 255, 0)),
                ("TOC DO: PWM %d  (bam + / - de chinh)" % sp, (255, 255, 0)),
                ("KHOANG CACH: %s cm" % fnum(filtered_distance), (0, 255, 255)),
                ("THO: %s cm | LOI: %d" % (fnum(ultra_dist.value if ultra_dist.value > 0 else None), ultra_fail_count),
                 (255, 255, 0)),
                ("W/S tien lui | A/D truot | Q/E xoay | SPACE dung", (200, 200, 200)),
                ("FPS: %.1f" % fps, (200, 200, 200)),
            ])
        # ---------------- DA KHOA VAT ----------------
        elif locked:
            small = cv2.resize(frame, None, fx=TRACK_SCALE, fy=TRACK_SCALE, interpolation=cv2.INTER_AREA)
            try:
                ok, box = tracker.update(small)
            except Exception:
                ok, box = False, None
            stable_w_ref = statistics.median(box_widths) if box_widths else None
            stable_h_ref = statistics.median(box_heights) if box_heights else None
            if ok and box is not None:
                bx, by, bw, bh = [int(v / TRACK_SCALE) for v in box]    # phong lai ve anh goc
                if is_plausible_box(bx, by, bw, bh, prev_center, stable_w_ref, stable_h_ref,
                                    lost_frames, frame, ref_hist):
                    bx, by, bw, bh = clamp_box_to_frame(bx, by, bw, bh)
                else:
                    ok = False
            if ok:
                lost_frames, lost_start = 0, None
                box_widths.append(bw)
                box_heights.append(bh)
                stable_w = int(statistics.median(box_widths))
                # sat mep anh thi khung bi cut, bu lai cho du
                if bx <= 5 and bw < stable_w:
                    bx, bw = max(0, bx - (stable_w - bw)), stable_w
                elif (bx + bw) >= FRAME_W - 5 and bw < stable_w:
                    bw = stable_w
                # van toc vat, de danh luc mat dau thi doan
                cx, cy = bx + bw / 2.0, by + bh / 2.0
                if prev_center is not None:
                    vel_x = 0.65 * (cx - prev_center[0]) * 0.75 + 0.35 * vel_x
                    vel_y = 0.6 * (cy - prev_center[1]) * 0.60 + 0.4 * vel_y
                prev_center = (cx, cy)
                last_good_box = (bx, by, bw, bh)
                x, y, w, h = bx, by, bw, bh
                active_tracking = True
            else:
                lost_frames += 1
                if last_good_box is not None and lost_frames <= LOST_GRACE_FRAMES:
                    # moi mat thoi, doan tiep theo van toc cu
                    gx, gy, gw, gh = last_good_box
                    x, y, w, h = clamp_box_to_frame(gx + vel_x * lost_frames * 0.45,
                                                    gy + vel_y * lost_frames * 0.25, gw, gh)
                    vel_x *= 0.75
                    vel_y *= 0.65
                    active_tracking = True
                else:
                    active_tracking = False
                    if lost_start is None:
                        lost_start = now
            # >>> con thay vat
            if active_tracking:
                centers.append(x + w / 2.0)
                error_x = statistics.median(centers) - FRAME_W / 2.0     # am: vat ben trai
                stable_h = statistics.median(box_heights) if box_heights else h
                if reference_box_h is None:
                    reference_box_h = stable_h
                if reference_dist is None and distance_valid and lost_frames == 0:
                    reference_dist = filtered_distance
                # uoc luong khoang cach theo chieu cao khung
                box_ratio = stable_h / max(reference_box_h, 1)
                est_cam_dist = reference_dist / max(box_ratio, 1e-3) if reference_dist is not None else None
                box_growth_rate = 0.0
                if previous_box_h is not None and lost_frames == 0 and now - previous_box_time > 0:
                    box_growth_rate = (stable_h - previous_box_h) / max(previous_box_h, 1) / (now - previous_box_time)
                previous_box_h, previous_box_time = stable_h, now
                # vat lao toi nhanh hoac gan qua thi chan
                if box_growth_rate >= CAMERA_STOP_RATE or (est_cam_dist is not None and est_cam_dist <= CAMERA_STOP_DIST_CM):
                    camera_block = True
                elif (est_cam_dist is None or est_cam_dist > CAMERA_RESUME_DIST_CM) and box_growth_rate < CAMERA_RESUME_RATE:
                    camera_block = False
                cv2.rectangle(display, (x, y), (x + w, y + h),
                              (0, 255, 0) if lost_frames == 0 else (0, 220, 120), 2)
                def center_strafe():
                    # dau tru vi truot ve phia vat
                    return -pid_x.update(error_x, now, allow_integral=True)
                if paused:
                    stop()
                    current_distance_duty = strafe_cmd = 0.0
                    last_move_dir = 0
                    status = "TAM DUNG (BAM SPACE DE CHAY LAI)"
                elif not distance_valid:
                    stop()
                    current_distance_duty = strafe_cmd = 0.0
                    last_move_dir = 0
                    pid_x.decay_integral(0.5)
                    pid_d.decay_integral(0.5)
                    status = "KHONG CO KHOANG CACH"
                # gan qua thi dung im, khong lui
                elif filtered_distance <= OBSTACLE_STOP_CM:
                    brake()
                    current_distance_duty = strafe_cmd = 0.0
                    last_move_dir = 0
                    pid_x.decay_integral(0.5)
                    pid_d.decay_integral(0.5)
                    status = "VAT CAN <= %.0fCM - DUNG" % OBSTACLE_STOP_CM
                # dung khoang cach roi, chi can giua
                elif DISTANCE_START_BACKWARD <= filtered_distance <= DISTANCE_START_FORWARD:
                    current_distance_duty = 0.0
                    last_move_dir = 0
                    pid_d.decay_integral(0.5)
                    if abs(error_x) > CENTER_DEAD:
                        strafe_cmd = center_strafe()
                        drive_strafe(strafe_cmd)
                        status = "VUNG AN TOAN - CAN GIUA"
                    else:
                        brake()
                        strafe_cmd = 0.0
                        pid_x.decay_integral(0.5)
                        status = "VUNG AN TOAN - DUNG"
                # gan -> lui
                elif filtered_distance < DISTANCE_START_BACKWARD:
                    strafe_cmd = 0.0
                    pid_x.decay_integral(0.5)
                    if last_move_dir == 1:
                        pid_d.decay_integral(0.2)
                    last_move_dir = -1
                    if filtered_distance >= DISTANCE_START_BACKWARD - BRAKE_LEAD_BACKWARD_CM:
                        stop()
                        current_distance_duty = 0.0
                        status = "THA TROI -> VUNG AN TOAN"
                    else:
                        raw_pid_d = pid_d.update(filtered_distance - TARGET_DISTANCE_CM, now, allow_integral=True)
                        target_duty = max(DISTANCE_MIN_PWM, min(DISTANCE_MAX_PWM, abs(raw_pid_d)))
                        current_distance_duty = step_duty(current_distance_duty, target_duty, now)
                        drive_distance(-1, current_distance_duty)
                        status = "PID LUI"
                # xa -> tien
                else:
                    if last_move_dir == -1:
                        pid_d.decay_integral(0.2)
                    last_move_dir = 1
                    if camera_block:
                        stop()
                        current_distance_duty = strafe_cmd = 0.0
                        pid_d.decay_integral(0.5)
                        status = "CAMERA DUNG KHAN CAP"
                    elif abs(error_x) > SOFT_CENTER_LIMIT or (abs(error_x) > CENTER_DEAD and filtered_distance <= 50.0):
                        # lech nhieu thi can giua xong moi tien
                        strafe_cmd = center_strafe()
                        current_distance_duty = 0.0
                        pid_d.decay_integral(0.6)
                        drive_strafe(strafe_cmd)
                        status = "PID CAN GIUA"
                    else:
                        if abs(error_x) > CENTER_DEAD:
                            strafe_cmd = center_strafe()
                        else:
                            strafe_cmd = 0.0
                            pid_x.decay_integral(0.5)
                        brake_edge_fwd = DISTANCE_START_FORWARD + BRAKE_LEAD_FORWARD_CM
                        if filtered_distance <= brake_edge_fwd:
                            stop()
                            current_distance_duty = strafe_cmd = 0.0
                            status = "THA TROI -> VUNG AN TOAN"
                        else:
                            raw_pid_d = pid_d.update(filtered_distance - TARGET_DISTANCE_CM, now,
                                                     allow_integral=(filtered_distance <= 49.0))
                            target_duty = compute_approach_forward_pwm(filtered_distance, raw_pid_d)
                            current_distance_duty = step_duty(current_distance_duty, target_duty, now)
                            drive_distance_and_strafe(1, current_distance_duty, strafe_cmd)
                            if filtered_distance <= brake_edge_fwd + APPROACH_SLOW_ZONE_CM:
                                status = "GIAM TOC -> %.0fCM" % DISTANCE_START_FORWARD
                            else:
                                status = "PID TIEN"
                # hien thong so + ghi log
                hud(display, [
                    ("LECH X: %.0f | TRUOT: %.2f" % (error_x, strafe_cmd), (0, 255, 255)),
                    ("KHOANG CACH: %s cm" % fnum(filtered_distance), (0, 255, 255)),
                    ("THO: %s cm" % fnum(raw_distance), (255, 255, 0)),
                    ("PWM: %.1f" % current_distance_duty, (255, 255, 0)),
                    ("KHUNG: %.2fx  CAM~%s" % (box_ratio, fnum(est_cam_dist, "%.0fcm")), (255, 255, 0)),
                    (status, (0, 255, 0)),
                    ("FPS: %.1f (%.0f ms/vong) | LOI SIEU AM: %d" % (fps, loop_dt * 1000, ultra_fail_count), (200, 200, 200)),
                ])
                log_writer.writerow([
                    "%.3f" % (now - t0), "%.1f" % error_x, "%.3f" % strafe_cmd,
                    fnum(filtered_distance).replace("---", ""), fnum(raw_distance).replace("---", ""),
                    "%.1f" % current_distance_duty, "%.3f" % box_ratio,
                    fnum(est_cam_dist).replace("---", ""), "%.1f" % fps, status])
                log_rows += 1
                if log_rows % 20 == 0:
                    log_file.flush()
            # >>> mat vat han
            else:
                strafe_cmd = 0.0
                pid_x.reset()
                pid_d.reset()
                if paused:
                    stop()
                    current_distance_duty = 0.0
                    last_move_dir = 0
                    status = "TAM DUNG (BAM SPACE DE CHAY LAI)"
                elif not distance_valid:
                    # khong biet truoc mat co gi nen dung
                    stop()
                    current_distance_duty = 0.0
                    last_move_dir = 0
                    status = "MAT DAU - KHONG CO SO DO - DUNG"
                elif filtered_distance <= OBSTACLE_STOP_CM:
                    unlock_all("DUNG (<= %.0fCM) - CHON VAT MOI" % OBSTACLE_STOP_CM)
                    status = "GAP VAT CAN - DUNG HAN"
                elif lost_start is not None and (now - lost_start) > LOST_UNLOCK_SEC:
                    unlock_all("MAT VAT > %.1fs - CHON VAT MOI" % LOST_UNLOCK_SEC)
                    status = "MAT DAU QUA LAU - DUNG HAN"
                elif abs(error_x) > CENTER_DEAD and now - lost_start < LOST_SEARCH_SEC:
                    current_distance_duty = 0.0
                    last_move_dir = 0
                    drive_strafe(-math.copysign(LOST_SEARCH_CMD, error_x))
                    status = "MAT DAU - TRUOT TIM VAT"
                elif now - lost_start > LOST_CRUISE_MAX_SEC:
                    stop()           # dung doi vat quay lai
                    current_distance_duty = 0.0
                    last_move_dir = 0
                    status = "MAT DAU - DUNG CHO VAT"
                else:
                    last_move_dir = 1
                    current_distance_duty = step_duty(current_distance_duty, LOST_CRUISE_PWM, now)
                    drive_distance(1, current_distance_duty)
                    status = "MAT DAU - CHAY CHAM (%.1fs)" % (
                        LOST_CRUISE_MAX_SEC - (now - lost_start) if lost_start else LOST_CRUISE_MAX_SEC)
                hud(display, [(status, (0, 165, 255)),
                              ("KHOANG CACH: %s cm" % fnum(filtered_distance), (0, 255, 255)),
                              ("PWM: %.1f" % current_distance_duty, (255, 255, 0)),
                              ("FPS: %.1f" % fps, (200, 200, 200))])
        # ---------------- CHUA KHOA ----------------
        elif roi is not None:
            x, y, w, h = roi
            cv2.rectangle(display, (x, y), (x + w, y + h), (0, 255, 255), 2)
            hud(display, [("BAM K DE KHOA", (0, 255, 255))])
        elif stop_message:
            hud(display, [(stop_message, (0, 0, 255))])
        else:
            hud(display, [("KHOANH VAT THE BANG CHUOT", (200, 200, 200)),
                          ("M: doi sang che do thu cong", (200, 200, 200)),
                          ("FPS: %.1f" % fps, (200, 200, 200))])
        cv2.imshow("MECANUM_PID", display)
        # --- xu ly phim bam ---
        key = cv2.waitKey(1) & 0xFF
        ch = chr(key).lower() if key != 255 else ""
        if key == 27:                                  # ESC
            break
        elif ch == 'm':
            set_manual_mode(not manual_mode)
        elif manual_mode:
            if ch in ("w", "a", "s", "d", "q", "e"):
                key_time[ch] = now
            elif ch in ("+", "="):                   # bam = cung duoc, do phai giu shift
                manual_speed = min(MANUAL_PWM_MAX, manual_speed + MANUAL_PWM_STEP)
                print("TOC DO THU CONG: PWM", manual_speed)
            elif ch in ("-", "_"):
                manual_speed = max(MANUAL_PWM_MIN, manual_speed - MANUAL_PWM_STEP)
                print("TOC DO THU CONG: PWM", manual_speed)
            elif ch == ' ':
                key_time.clear()
                man_f = man_s = man_r = 0.0
                brake()
        elif ch == 'k' and not locked and roi is not None:
            lock_target(frame)
            print("DA KHOA VAT THE (mat dau chay cham toi da %.1fs, dung o <= %.0fCM)" % (LOST_CRUISE_MAX_SEC, OBSTACLE_STOP_CM))
        elif ch == ' ':
            paused = not paused
            if paused:
                stop()
                current_distance_duty = 0.0
            print("TAM DUNG" if paused else "CHAY TIEP")
        elif ch == 'l':
            unlock_all(None)
            paused = False
            print("DA HUY KHOA")
# thoat thi nho tat het
finally:
    running = False
    ultra_stop.set()
    ultra_proc.join(timeout=0.5)
    stop()
    time.sleep(0.1)
    for pwm in pwms.values():
        pwm.stop()
    try:
        log_file.close()
    except Exception:
        pass
    cam.stop()
    cv2.destroyAllWindows()
    GPIO.cleanup()
