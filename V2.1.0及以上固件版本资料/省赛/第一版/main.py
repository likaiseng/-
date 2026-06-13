# main_A.py — 单车搬运，无通信，视觉保持，阶段可重试
import math, time
from machine import Timer, UART, Pin
from seekfree import IMU660RX, MOTOR_CONTROLLER
from smartcar import encoder, ticker
from display import LCD_Drv, LCD
import machine

print("A车启动 - 单车模式")

import config
import hardware
import control
from control import CircleToAngleTask

button_start = Pin('C15', Pin.IN, Pin.PULL_UP)
led = Pin('C4', Pin.OUT)

# 启动LED闪烁
time.sleep(1)
for _ in range(3):
    led.low(); time.sleep_ms(100); led.high(); time.sleep_ms(100)

# ---- 硬件初始化 ----
try:
    cs = Pin('B29', Pin.OUT, value=True); cs.high(); cs.low()
    rst = Pin('B31', Pin.OUT, value=True)
    dc  = Pin('B5',  Pin.OUT, value=True)
    blk = Pin('C21', Pin.OUT, value=True)
    drv = LCD_Drv(SPI_INDEX=2, BAUDRATE=60000000, DC_PIN=dc, RST_PIN=rst, LCD_TYPE=LCD_Drv.LCD200_TYPE)
    lcd = LCD(drv)
    lcd.color(0xFFFF, 0x0000); lcd.mode(1); lcd.clear(0x0000)

    imu_raw = IMU660RX(); imu_raw.info()
    imu = hardware.IMUDriver(imu_raw)
    imu.calibrate_gyro(); imu.calibrate_acc(); imu.init_attitude_from_acc()

    enc_ur = encoder("D13","D14",False); enc_ul = encoder("D15","D16",False); enc_md = encoder("C0","C1",False)
    ed_ur = hardware.EncoderDelta(enc_ur); ed_ul = hardware.EncoderDelta(enc_ul); ed_md = hardware.EncoderDelta(enc_md)

    mdrv_ur = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C30_DIR_C31,13000,duty=0,invert=False)
    mdrv_ul = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_C28_DIR_C29,13000,duty=0,invert=False)
    mdrv_md = MOTOR_CONTROLLER(MOTOR_CONTROLLER.PWM_D4_DIR_D5,13000,duty=0,invert=False)
    motor_ur = hardware.Motor(ed_ur, mdrv_ur, "UR")
    motor_ul = hardware.Motor(ed_ul, mdrv_ul, "UL")
    motor_md = hardware.Motor(ed_md, mdrv_md, "MD")

    chassis_ctrl = control.ChassisController(motor_ur, motor_ul, motor_md)
    chassis_ctrl.init_pids()

    odo = hardware.Odometry(config.WHEEL_R, config.L)
    odo.set_active(True)
except Exception as e:
    print("初始化失败:", e)
    while True: time.sleep(1)

# ---- Ticker（IMU和编码器）----
def imu_cb(t): imu.update_all()
tick_imu = ticker(2); tick_imu.capture_list(imu_raw); tick_imu.callback(imu_cb); tick_imu.start(5)

def enc_cb(t): ed_ur.update(); ed_ul.update(); ed_md.update()
tick_enc = ticker(1); tick_enc.callback(enc_cb); tick_enc.capture_list(enc_ur,enc_ul,enc_md); tick_enc.start(10)

# ---- 视觉接收（UART5，在控制周期中轮询）----
vis_data = {"offset": 0, "area": 0, "confidence": 0.0, "valid": False}
uart_vis = UART(5, 115200)

def poll_vis():
    global vis_data
    if uart_vis.any():
        line = uart_vis.readline()
        if line:
            try: raw = line.decode().strip()
            except: raw = ""
            try:
                parts = raw.split(',')
                if len(parts) == 4:
                    cx = int(parts[0]); center_y = int(parts[1]); scores = float(parts[3])
                    offset = cx - 190
                    vis_data["offset"] = offset; vis_data["area"] = center_y
                    vis_data["confidence"] = scores; vis_data["valid"] = True
            except: pass

# ---- 任务队列与控制定时器 ----
task_queue = []
current_task = None
last_us = time.ticks_us()
mission_phase = 0          # 0=空闲, 1=粗定位, 2=视觉推出, 3=回家
start_yaw = 0.0            # 初始航向，用于回家

def ctrl_handler(t):
    global last_us, current_task, task_queue, vis_data, mission_phase, led, start_yaw
    now = time.ticks_us()
    dt = time.ticks_diff(now, last_us) / 1_000_000.0
    if dt <= 0 or dt > 1.0: dt = config.CONTROL_PERIOD_MS / 1000.0
    last_us = now

    # 轮询视觉
    poll_vis()

    chassis_ctrl.update_all(dt)
    speeds = chassis_ctrl.get_wheel_speeds()
    odo.update(speeds, math.radians(imu.yaw), dt)

    # 任务调度（无条件执行，不依赖phase）
    if current_task is None and task_queue:
        current_task = task_queue.pop(0)
        if hasattr(current_task, 'start'):
            if isinstance(current_task, control.MoveTask):
                current_task.start(odo, imu.yaw)
            elif isinstance(current_task, control.RotationTask):
                pass
            elif isinstance(current_task, control.SearchTargetTask):
                pass
            elif isinstance(current_task, control.PreciseSteppingAlignTask):
                current_task.start(imu.yaw)
            elif isinstance(current_task, control.VisualApproachTask):
                current_task.start()
            elif isinstance(current_task, control.StepStrafeTask):
                current_task.start()
            elif isinstance(current_task, CircleToAngleTask):
                current_task.start()
            else:
                try: current_task.start()
                except: pass

    if current_task is not None:
        done = False
        if isinstance(current_task, control.RotationTask):
            done = current_task.update(imu, chassis_ctrl, dt)
        elif isinstance(current_task, control.MoveTask):
            done = current_task.update(imu, chassis_ctrl, odo, dt)
        elif isinstance(current_task, control.SearchTargetTask):
            done = current_task.update(chassis_ctrl, vis_data, dt)
        elif isinstance(current_task, control.PreciseSteppingAlignTask):
            done = current_task.update(imu, chassis_ctrl, dt, vis_data)
        elif isinstance(current_task, control.VisualApproachTask):
            done = current_task.update(imu, chassis_ctrl, dt, vis_data)
        elif isinstance(current_task, control.StepStrafeTask):
            done = current_task.update(imu, chassis_ctrl, dt, vis_data)
        elif isinstance(current_task, CircleToAngleTask):
            done = current_task.update(imu, chassis_ctrl, dt)
        if done:
            current_task = None
            print("任务完成")

    # LCD显示
    lcd.clear(0x0000)
    lcd.str16(40, 50, "Phase:{}".format(mission_phase), 0xFFFF)
    lcd.str16(40, 70, "X:{:.2f} Y:{:.2f}".format(odo.x, odo.y), 0xFFFF)
    lcd.str16(40, 90, "Yaw:{:.1f}".format(imu.yaw), 0xFFFF)
    if vis_data["valid"]:
        lcd.str16(44, 130, "off:{}".format(vis_data["offset"]), 0xFFFF)
        lcd.str16(44, 150, "cy:{}".format(vis_data["area"]), 0xFFFF)
        lcd.str16(44, 170, "conf:{:.2f}".format(vis_data["confidence"]), 0xFFFF)
    else:
        lcd.str16(44, 170, "no vis", 0xFFFF)

tim_ctrl = Timer(-1)
tim_ctrl.init(period=config.CONTROL_PERIOD_MS, mode=Timer.PERIODIC, callback=ctrl_handler)

# ================= 启动函数 =================
print("按C15启动/重试，阶段1-3自动流转")
k = 0.877  # 速度系数

def start_mission(phase):
    global mission_phase, start_yaw, task_queue, current_task
    if phase == 0:                     # 紧急停止 / 重置
        task_queue.clear()
        current_task = None
        chassis_ctrl.stop()
        mission_phase = 0
        return

    mission_phase = phase
    task_queue.clear()
    current_task = None

    if phase == 1:
        # 阶段1：粗定位
        start_yaw = imu.yaw
        odo.reset_pose(0, 0)
        task_queue.append(control.MoveTask(distance=0.9, max_speed=0.45, decel_dist=0.2,
                                           min_speed=0.1, tolerance=0.03, timeout=10))
        task_queue.append(control.RotationTask(85, fast_omega=0.27, decel_thresh=20.0,
                                               min_omega=0.4, tolerance=3.0, pid_enter=15.0))
        time.sleep(1)
        task_queue.append(control.MoveTask(distance=1.30, max_speed=0.3, decel_dist=0.2,
                                           min_speed=0.1, tolerance=0.03, timeout=10))
        print("阶段1: 粗定位开始")

    elif phase == 2:
        # 阶段2：视觉搜索 + 推出第一个物体（不含返回）
        vis_data["valid"] = False
        task_queue.append(control.SearchTargetTask(search_omega=0.4, timeout=30))
        task_queue.append(control.PreciseSteppingAlignTask(step_angle=5.0, dead_zone=20,
                                                            stable_frames=7, max_iter=15, timeout=12))
        task_queue.append(control.VisualApproachTask(forward_speed=0.354, visual_gain=0.04,
                                                      target_cy=175.0, offset_dead_zone=10, timeout=15, sign=-1))
        task_queue.append(control.MoveTask(distance=-0.01, max_speed=0.32, decel_dist=0.02,
                                             min_speed=0.45, tolerance=0.01, timeout=3))
        task_queue.append(CircleToAngleTask(vx=0.084*k, vy=0.3322*k, omega=1.3*k,
                                             target_abs=90, tolerance=3, decel_angle=20))
        task_queue.append(control.StepStrafeTask(step_time=0.1, step_vy=2.8, dead_zone=8,
                                                  stable_frames=3, max_steps=50, timeout=15))
        task_queue.append(control.MoveTask(distance=0.7, max_speed=0.73, decel_dist=0.2,
                                            min_speed=0.1, tolerance=0.03, timeout=10))
        task_queue.append(control.MoveTask(distance=-0.11, max_speed=0.32, decel_dist=0.02,
                                            min_speed=0.45, tolerance=0.01, timeout=3))
        task_queue.append(control.StepStrafeTask(step_time=0.1, step_vy=2.8, dead_zone=8,
                                                  stable_frames=3, max_steps=50, timeout=15))
        task_queue.append(control.MoveTask(distance=1.2, max_speed=0.73, decel_dist=0.2,
                                            min_speed=0.1, tolerance=0.03, timeout=10))
        task_queue.append(control.MoveTask(distance=-0.2, max_speed=0.52, decel_dist=0.02,
                                            min_speed=0.45, tolerance=0.01, timeout=3))
        print("阶段2: 推第一个物体")

    elif phase == 3:
        # 阶段3：返回中心（掉头180°，走1.5米）
        task_queue.append(control.RotationTask(270, fast_omega=0.35, decel_thresh=20.0,
                                                min_omega=0.4, tolerance=3.0, pid_enter=15.0))
        task_queue.append(control.MoveTask(1.6, max_speed=0.4, decel_dist=0.2,
                                            min_speed=0.1, tolerance=0.03, timeout=10))
        print("阶段3: 返回中心")

    elif phase == 4:
        # 阶段4：视觉搜索 + 推出第二个物体（动作同阶段2，参数可根据需要微调）
        vis_data["valid"] = False
        task_queue.append(control.SearchTargetTask(search_omega=0.4, timeout=30))
        task_queue.append(control.PreciseSteppingAlignTask(step_angle=5.0, dead_zone=20,
                                                            stable_frames=7, max_iter=15, timeout=12))
        task_queue.append(control.VisualApproachTask(forward_speed=0.34, visual_gain=0.04,
                                                      target_cy=162.0, offset_dead_zone=10, timeout=15, sign=-1))
        task_queue.append(control.MoveTask(distance=-0.08, max_speed=0.32, decel_dist=0.02,
                                            min_speed=0.45, tolerance=0.01, timeout=3))
        task_queue.append(CircleToAngleTask(vx=0.084*k, vy=0.3322*k, omega=1.3*k,
                                               target_abs=-270, tolerance=3, decel_angle=20))
        task_queue.append(control.StepStrafeTask(step_time=0.1, step_vy=2.50, dead_zone=4,
                                                  stable_frames=3, max_steps=50, timeout=15))
        task_queue.append(control.MoveTask(distance=0.8, max_speed=0.53, decel_dist=0.2,
                                            min_speed=0.1, tolerance=0.03, timeout=10))
        task_queue.append(control.MoveTask(distance=-0.1, max_speed=0.42, decel_dist=0.02,
                                            min_speed=0.45, tolerance=0.01, timeout=3))
        task_queue.append(control.StepStrafeTask(step_time=0.1, step_vy=2.8, dead_zone=4,
                                                  stable_frames=3, max_steps=50, timeout=15))
        task_queue.append(control.MoveTask(distance=1.1, max_speed=0.53, decel_dist=0.2,
                                            min_speed=0.1, tolerance=0.03, timeout=10))
        task_queue.append(control.MoveTask(distance=-0.2, max_speed=0.52, decel_dist=0.02,
                                            min_speed=0.45, tolerance=0.01, timeout=3))
        print("阶段4: 推第二个物体")

    elif phase == 5:
        # 阶段5：回家（回到阶段1建立的绝对原点）
        err_x = -odo.x
        err_y = -odo.y
        dist = math.sqrt(err_x*err_x + err_y*err_y)
        if dist < 0.1:
            print("已在原点附近，跳过回家")
            mission_phase = 0
            return
        target_yaw_home = math.degrees(math.atan2(err_y, err_x))
        while target_yaw_home > 180: target_yaw_home -= 360
        while target_yaw_home < -180: target_yaw_home += 360
        task_queue.append(control.RotationTask(target_yaw_home, fast_omega=0.45, decel_thresh=20.0,
                                               min_omega=0.4, tolerance=3.0, pid_enter=15.0))
        task_queue.append(control.MoveTask(dist, max_speed=0.4, decel_dist=0.2,
                                           min_speed=0.1, tolerance=0.03, timeout=10))
        task_queue.append(control.RotationTask(start_yaw, fast_omega=0.5, decel_thresh=20.0,
                                               min_omega=0.4, tolerance=3.0, pid_enter=15.0))
        print("阶段5: 回家开始")

# ================= 主循环 =================
mission_phase = 0
last_print_time = 0   # 用于调试打印的计时器

while True:
    # 按钮处理：短按启动或重试
    if button_start.value() == 0:
        time.sleep_ms(50)          # 消抖
        if button_start.value() != 0:
            continue
        if mission_phase == 0:
            # 空闲 → 从阶段1开始
            start_mission(1)
        else:
            # 正在执行某阶段 → 重试当前阶段
            print("重试阶段 %d" % mission_phase)
            start_mission(mission_phase)

    # 自动阶段切换（当前队列空且没有正在执行的任务时）
    if mission_phase != 0 and not task_queue and current_task is None:
        if mission_phase == 1:
            start_mission(2)
        elif mission_phase == 2:
            start_mission(3)      # 推完第一个 → 返回中心
        elif mission_phase == 3:
            start_mission(4)      # 返回完成 → 推第二个
        elif mission_phase == 4:
            start_mission(5)      # 推完第二个 → 回家
        elif mission_phase == 5:
            print("===== 全部任务完成 =====")
            chassis_ctrl.stop()
            mission_phase = 0
            time.sleep(2)

    # 调试打印（每500ms通过USB输出状态）
    now = time.ticks_ms()
    if mission_phase != 0 and (task_queue or current_task is not None):
        if time.ticks_diff(now, last_print_time) >= 500:
            if isinstance(current_task, control.RotationTask):
                tname = "[Rotate]"
            elif isinstance(current_task, control.MoveTask):
                tname = "[Move]"
            elif isinstance(current_task, control.SearchTargetTask):
                tname = "[Search]"
            elif isinstance(current_task, control.PreciseSteppingAlignTask):
                tname = "[PAlign]"
            elif isinstance(current_task, control.VisualApproachTask):
                tname = "[Approach]"
            elif isinstance(current_task, CircleToAngleTask):
                tname = "[Circle]"
            else:
                tname = "[...]"
            line = "{} x={:.2f} y={:.2f} yaw={:.1f}".format(tname, odo.x, odo.y, imu.yaw)
            print(line)
            last_print_time = now

    time.sleep(0.02)








