# main.py — 底盘测试模式专用版
import math, time
from machine import Pin
from seekfree import IMU660RX, MOTOR_CONTROLLER, WIRELESS_UART
from smartcar import encoder, ticker
from display import LCD_Drv, LCD

print("底盘测试模式 - 短按切换动作")

import config
import hardware
import control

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
    
    # === 无线初始化 ===
    wireless = WIRELESS_UART(460800)
    wireless.send_str("测试模式启动\n")
except Exception as e:
    print("初始化失败:", e)
    while True: time.sleep(1)

# ---- Ticker（IMU和编码器）----
def imu_cb(t): imu.update_all()
tick_imu = ticker(2); tick_imu.capture_list(imu_raw); tick_imu.callback(imu_cb); tick_imu.start(5)

def enc_cb(t): ed_ur.update(); ed_ul.update(); ed_md.update()
tick_enc = ticker(1); tick_enc.callback(enc_cb); tick_enc.capture_list(enc_ur,enc_ul,enc_md); tick_enc.start(10)

# ---- 测试模式变量 ----
test_step = 0      # 直接进入阶跃测试
last_print_time = 0
step_names = ["前进0.3m/s", "右移0.2m/s", "旋转0.5r/s", "圆弧运动", "停止", "阶跃测试"]
last_btn_time = 0   # 按钮防抖计时

# ---- 自动调参状态 ----
auto_tune_running = False
auto_tune_start_time = 0
auto_tune_base_yaw = 0.0
auto_tune_wait_until = 0

lcd.clear(0x0000)

while True:
    now = time.ticks_ms()
    dt = config.CONTROL_PERIOD_MS / 1000.0

    # ===== 外环（航向角度PID）测试：锁定航向，用手推来测试回正 =====
    if not auto_tune_running:
        if time.ticks_diff(now, auto_tune_wait_until) > 0:
            chassis_ctrl.stop()
            time.sleep_ms(200)
            # 启用航向锁定，锁住当前yaw
            chassis_ctrl.enable_heading_hold(imu.yaw)
            auto_tune_running = True
            auto_tune_start_time = now
            auto_tune_base_yaw = imu.yaw
            print("[HEADING HOLD] locked at %.1f deg" % imu.yaw)
    else:
        # 持续锁定航向（vx=0, vy=0, omega=0），外环自动修正
        chassis_ctrl.set_velocity(0.0, 0.0, 0.0, imu, dt)

    # ===== 更新底盘 =====
    chassis_ctrl.update_all(dt)
    speeds = chassis_ctrl.get_wheel_speeds()
    odo.update(speeds, math.radians(imu.yaw), dt)

    # ===== 计算目标轮速（逆运动学，含omega）=====
    vx = chassis_ctrl.cmd_vx
    vy = chassis_ctrl.cmd_vy
    vo = chassis_ctrl.cmd_omega
    L = config.L
    wr = config.WHEEL_R
    tgt_ul = (vy * config.COS60 - vx * config.COS30 + L * vo) / wr
    tgt_ur = (vy * config.COS60 + vx * config.COS30 + L * vo) / wr
    tgt_md = (-vy + L * vo) / wr

    # ===== 无线示波器：外环调参关键信号 =====
    yaw_error = control.angle_diff(chassis_ctrl._heading_setpoint, imu.yaw)
    wireless.send_oscilloscope(
        yaw_error,                    # ch0 角度误差(deg) ← 外环核心指标
        chassis_ctrl._target_omega,   # ch1 外环输出 target_omega(rad/s)
        imu.gyro_z,                   # ch2 实际角速度(rad/s)
        chassis_ctrl._correction,     # ch3 内环输出 omega修正量
        chassis_ctrl._heading_setpoint, # ch4 目标航向(deg)
        imu.yaw,                      # ch5 实际航向(deg)
        chassis_ctrl.cmd_omega,       # ch6 最终omega指令
        0.0                           # ch7
    )

    # ===== LCD + 打印 =====
    if time.ticks_diff(now, last_print_time) >= 200:
        last_print_time = now
        yaw_err = abs(control.angle_diff(chassis_ctrl._heading_setpoint, imu.yaw))
        lcd.clear(0x0000)
        lcd.str16(40, 30, "HDG HOLD TEST", 0x07E0)
        lcd.str16(40, 60, "err=%.1f deg" % yaw_err, 0xFFFF)
        lcd.str16(40, 90, "om t=%.2f a=%.2f" % (chassis_ctrl._target_omega, imu.gyro_z), 0xFF00)
        lcd.str16(40, 120, "corr=%.2f" % chassis_ctrl._correction, 0xFFFF)
        print("HDG err=%.1f | tgt_om=%.2f | act_om=%.2f | corr=%.2f" % (
            yaw_err, chassis_ctrl._target_omega, imu.gyro_z, chassis_ctrl._correction))

    time.sleep(0.02)