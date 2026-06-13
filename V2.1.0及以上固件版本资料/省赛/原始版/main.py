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
test_step = 0       # 0=前进, 1=横移, 2=旋转, 3=圆弧, 4=停止
last_print_time = 0
step_names = ["前进0.3m/s", "右移0.2m/s", "旋转0.5r/s", "圆弧运动", "停止"]
last_btn_time = 0   # 按钮防抖计时

lcd.clear(0x0000)
lcd.str16(40, 30, "== 测试模式 ==", 0x07FF)
lcd.str16(40, 60, "短按切换动作", 0xFFFF)
lcd.str16(40, 90, "停止", 0xF800)

while True:
    now = time.ticks_ms()
    
    # ===== 短按检测（带防抖）=====
    if button_start.value() == 0 and time.ticks_diff(now, last_btn_time) > 300:
        time.sleep_ms(50)
        if button_start.value() == 0:  # 消抖确认
            last_btn_time = now
            
            # 停下当前动作
            chassis_ctrl.stop()
            time.sleep_ms(100)
            
            # 切换下一步
            test_step = (test_step + 1) % 5
            wireless.send_str(">> " + step_names[test_step] + "\n")
            print(">> " + step_names[test_step])
            
            lcd.clear(0x0000)
            lcd.str16(40, 30, "== 测试模式 ==", 0x07FF)
            lcd.str16(40, 60, "短按切换动作", 0xFFFF)
            lcd.str16(40, 120, ">>> " + step_names[test_step], 0x07FF)
    
    # ===== 持续输出指令 =====
    dt = config.CONTROL_PERIOD_MS / 1000.0
    
        if test_step == 0:
        chassis_ctrl.enable_heading_hold(imu.yaw)
        chassis_ctrl.set_velocity(0.15, 0.0, 0.0, imu, dt)
    elif test_step == 1:
        chassis_ctrl.enable_heading_hold(imu.yaw)
        chassis_ctrl.set_velocity(0.0, 0.1, 0.0, imu, dt)
    elif test_step == 2:
        chassis_ctrl.disable_heading_hold()
        chassis_ctrl.set_velocity(0.0, 0.0, 0.25, None, dt)
    elif test_step == 3:
        chassis_ctrl.disable_heading_hold()
        chassis_ctrl.set_velocity(0.05, 0.1, 0.2, None, dt)
    elif test_step == 4:
        chassis_ctrl.set_velocity(0.0, 0.0, 0.0, None, dt)
    
    # 更新底盘 + odometry
    chassis_ctrl.update_all(dt)
    speeds = chassis_ctrl.get_wheel_speeds()
    odo.update(speeds, math.radians(imu.yaw), dt)
    m = chassis_ctrl.motors
    
        # ===== 每20ms发无线示波器（8通道）=====
        # ch0:UR目标  ch1:UR实际  ch2:UL目标  ch3:UL实际
        # ch4:MD目标  ch5:MD实际  ch6:cmd_vx   ch7:cmd_omega
        targets = [m[i].pid.setpoint if m[i].pid else 0 for i in range(3)]
        wireless.send_oscilloscope(
            targets[0],     # ch0 UR目标速度
            speeds[0],      # ch1 UR实际速度
            targets[1],     # ch2 UL目标速度
            speeds[1],      # ch3 UL实际速度
            targets[2],     # ch4 MD目标速度
            speeds[2],      # ch5 MD实际速度
            chassis_ctrl.cmd_vx,    # ch6 vx指令
            chassis_ctrl.cmd_omega  # ch7 omega指令
        )
    
    # ===== 每500ms LCD + USB打印 =====
    if time.ticks_diff(now, last_print_time) >= 500:
        lcd.str16(40, 150, "x:{:.2f} y:{:.2f}".format(odo.x, odo.y), 0xFFFF)
        lcd.str16(40, 170, "yaw:{:.1f}".format(imu.yaw), 0xFFFF)
        
        line = "tst{} {} vx={:.2f} vy={:.2f} om={:.2f}".format(
            test_step, step_names[test_step],
            chassis_ctrl.cmd_vx, chassis_ctrl.cmd_vy, chassis_ctrl.cmd_omega)
        print(line)
        wireless.send_str(line + "\n")
        
        # 三个轮子各自目标 vs 实际 vs 前馈 vs 占空比
        for i, name in enumerate(["UR", "UL", "MD"]):
            line = "  {:>2s} tgt={:.2f} cur={:.2f} ffwd={:d} duty={:d}".format(
                name, targets[i], speeds[i],
                m[i].feedforward, m[i].last_duty)
            print(line)
            wireless.send_str(line + "\n")
        last_print_time = now
    
    time.sleep(0.02)








