# hardware.py

import math
import time
import config



# ================= IMU 驱动 =================
class IMUDriver:
    def __init__(self, imu_obj):
        self.imu = imu_obj
        self.Q = [1.0, 0.0, 0.0, 0.0]
        self.I_ex, self.I_ey, self.I_ez = 0.0, 0.0, 0.0
        self.gyro_offset = [0.0, 0.0, 0.0]
        self.acc_offset  = [0.0, 0.0, 0.0]
        self.data = {'acc_x':0.0,'acc_y':0.0,'acc_z':0.0,'gyro_x':0.0,'gyro_y':0.0,'gyro_z':0.0}
        self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
        self._last_yaw = 0.0
        self.dir_change = 0
        self.gyro_z = 0.0   # 用于提供给角速度内环
        self._last_update_time =time.ticks_us()

    @staticmethod
    def _fast_inv_sqrt(x):
        return 1.0/math.sqrt(x) if x>0 else 0.0

    def calibrate_gyro(self):
        print(">>> 陀螺校准...")
        for _ in range(50):
            try: self.imu.read()
            except: self.imu.get()
            time.sleep_ms(5)
        sx=sy=sz=0.0
        for _ in range(100):
            try: d=self.imu.read()
            except: d=self.imu.get()
            sx+=d[3]; sy+=d[4]; sz+=d[5]
            time.sleep_ms(5)
        self.gyro_offset=[sx/100, sy/100, sz/100]
        print(f" Zero: {self.gyro_offset}")

    def calibrate_acc(self):
        print(">>> 加计校准...")
        sx=sy=sz=0.0
        for _ in range(100):
            try: d=self.imu.read()
            except: d=self.imu.get()
            sx+=d[0]; sy+=d[1]; sz+=d[2]
            time.sleep_ms(5)
        self.acc_offset = [sx/100, sy/100, sz/100-512]
        print(f" Zero acc: {self.acc_offset}")

    def init_attitude_from_acc(self):
        raw = self.imu.get()
        ax = (float(raw[0]) - self.acc_offset[0]) * config.ACC_G_PER_LSB
        ay = (float(raw[1]) - self.acc_offset[1]) * config.ACC_G_PER_LSB
        az = (float(raw[2]) - self.acc_offset[2]) * config.ACC_G_PER_LSB
        n = self._fast_inv_sqrt(ax*ax+ay*ay+az*az)
        if n==0: return
        ax*=n; ay*=n; az*=n
        r = math.atan2(ay, az)
        p = math.asin(-ax)
        cr=math.cos(r*0.5); sr=math.sin(r*0.5)
        cp=math.cos(p*0.5); sp=math.sin(p*0.5)
        self.Q = [cr*cp, sr*cp, cr*sp, -sr*sp]

    def update_raw(self):
        raw = self.imu.get()
        if len(raw)<6: return
        ax_raw = float(raw[0]) - self.acc_offset[0]
        ay_raw = float(raw[1]) - self.acc_offset[1]
        az_raw = float(raw[2]) - self.acc_offset[2]
        ax = ax_raw * config.ACC_G_PER_LSB
        ay = ay_raw * config.ACC_G_PER_LSB
        az = az_raw * config.ACC_G_PER_LSB
        gx = (float(raw[3])-self.gyro_offset[0])*config.GYRO_DPS_PER_LSB*(math.pi/180)
        gy = (float(raw[4])-self.gyro_offset[1])*config.GYRO_DPS_PER_LSB*(math.pi/180)
        gz = (float(raw[5])-self.gyro_offset[2])*config.GYRO_DPS_PER_LSB*(math.pi/180)
        a = config.ALPHA
        self.data['acc_x']  = ax*(1-a)+self.data['acc_x']*a
        self.data['acc_y']  = ay*(1-a)+self.data['acc_y']*a
        self.data['acc_z']  = az*(1-a)+self.data['acc_z']*a
        self.data['gyro_x'] = gx
        self.data['gyro_y'] = gy
        self.data['gyro_z'] = gz
        self.gyro_z = gz   # 新增，方便外部获取角速度

    def ahrs_update(self,dt):
        gx, gy, gz = self.data['gyro_x'], self.data['gyro_y'], self.data['gyro_z']
        ax, ay, az = self.data['acc_x'], self.data['acc_y'], self.data['acc_z']
        ht = 0.5*dt
        q0, q1, q2, q3 = self.Q
        n = self._fast_inv_sqrt(ax*ax+ay*ay+az*az)
        if n==0: return
        ax*=n; ay*=n; az*=n
        vx=2*(q1*q3 - q0*q2)
        vy=2*(q0*q1 + q2*q3)
        vz=q0*q0 - q1*q1 - q2*q2 + q3*q3
        ex=ay*vz-az*vy; ey=az*vx-ax*vz; ez=ax*vy-ay*vx
        self.I_ex+=ht*ex; self.I_ey+=ht*ey; self.I_ez+=ht*ez
        lim = config.IMU_INTEGRAL_LIMIT/config.KI_IMU if config.KI_IMU>0 else 10
        self.I_ex=max(-lim,min(lim,self.I_ex))
        self.I_ey=max(-lim,min(lim,self.I_ey))
        self.I_ez=max(-lim,min(lim,self.I_ez))
        gx+=config.KP_IMU*ex+config.KI_IMU*self.I_ex
        gy+=config.KP_IMU*ey+config.KI_IMU*self.I_ey
        gz+=config.KP_IMU*ez+config.KI_IMU*self.I_ez
        hgx=2*ht*gx; hgy=2*ht*gy; hgz=2*ht*gz
        d2=hgx**2+hgy**2+hgz**2
        q0n=(1-d2/8)*q0+(-q1*gx-q2*gy-q3*gz)*ht
        q1n=(1-d2/8)*q1+( q0*gx+q2*gz-q3*gy)*ht
        q2n=(1-d2/8)*q2+( q0*gy-q1*gz+q3*gx)*ht
        q3n=(1-d2/8)*q3+( q0*gz+q1*gy-q2*gx)*ht
        nq = self._fast_inv_sqrt(q0n**2+q1n**2+q2n**2+q3n**2)
        if nq==0: return
        self.Q=[q0n*nq,q1n*nq,q2n*nq,q3n*nq]
        q0,q1,q2,q3=self.Q
        sp=-2*q1*q3+2*q0*q2; sp=max(-1,min(1,sp))
        self.pitch=math.asin(sp)*180/math.pi
        self.roll=math.atan2(2*q2*q3+2*q0*q1,-2*q1*q1-2*q2*q2+1)*180/math.pi
        raw_yaw=math.atan2(2*q1*q2+2*q0*q3,-2*q2*q2-2*q3*q3+1)*180/math.pi
        yaw_change=raw_yaw-self._last_yaw
        if yaw_change>180: yaw_change-=360
        elif yaw_change<-180: yaw_change+=360
        if abs(yaw_change)<config.DEAD_ZONE_THRESHOLD: self.yaw=self._last_yaw
        else: self.yaw=raw_yaw
        yd=self.yaw-self._last_yaw
        if yd<-350: self.dir_change+=1
        elif yd>350: self.dir_change-=1
        self._last_yaw=self.yaw

    def update_all(self):
        now = time.ticks_us()
        dt = time.ticks_diff(now, self._last_update_time) / 1_000_000.0
        self._last_update_time = now
        self.update_raw()
        self.ahrs_update(dt)   # 传入实际dt

# ================= 编码器增量 =================
class EncoderDelta:
    def __init__(self, enc):
        self.enc = enc
        self.delta = 0
    def update(self):
        raw = self.enc.get()
        if raw > 0x7FFFFFFF: raw -= 0x100000000
        self.delta += raw
    def read_and_clear(self):
        d = self.delta
        self.delta = 0
        return d


# ================= 电机驱动 =================
class Motor:
    def __init__(self, enc_delta, motor_driver, name, cpr=1024, ratio=3.7):
        self.enc_delta = enc_delta
        self.motor = motor_driver
        self.name = name
        self.cpr = cpr
        self.ratio = ratio
        self.current_speed = 0.0
        self.pid = None
        self.feedforward = 0
        self.last_duty = 0

        # 从 config 读取自己的独立标定参数
        calib = config.MOTOR_CALIB.get(name, {})
        self.static_comp = calib.get("static_comp", 2000)
        self.dyn_gain = calib.get("dyn_gain", 60)

    def set_pid(self, pid_controller):
        self.pid = pid_controller

    def set_feedforward(self, duty):
        self.feedforward = duty

    def set_target(self, target):
        if self.pid: self.pid.set_setpoint(target)

    def reset_pid(self):
        if self.pid: self.pid.reset()

    def update_speed_and_control(self, dt):
        delta_pulses = self.enc_delta.read_and_clear()
        enc_speed = (delta_pulses / self.cpr) * (2 * math.pi) / dt if dt > 0 else 0
        self.raw_speed = enc_speed / self.ratio
        # 【新增】一级低通滤波，0.15新值 + 0.85旧值（强烈平滑）
        self.current_speed = 0.30 * self.raw_speed + 0.70 * self.current_speed
        if self.pid:
            pid_out = self.pid.update(self.current_speed, dt)
            duty = int(pid_out + self.feedforward)
            lo, hi = self.pid.output_limit
            duty = max(lo, min(hi, duty))
            self._last_duty = duty
            self.last_duty = duty
            self.motor.duty(duty)

    def stop(self):
        self.motor.duty(0)


# ================= 里程计 =================
class Odometry:
    def __init__(self, wheel_radius=0.035, wheel_base_radius=0.072, min_vel=0.005, lpf_alpha=0.8):
        self.wheelR = wheel_radius
        self.L = wheel_base_radius
        self.min_vel = min_vel
        self.lpf_alpha = lpf_alpha
        self.x=0.0; self.y=0.0
        self.vx_body=0.0; self.vy_body=0.0
        self._active=True; self._paused=False
        self._filt_speeds=[0.0,0.0,0.0]
        self._coeff_vx_ur= 0.5773503
        self._coeff_vx_ul=-0.5773503
        self._coeff_vx_md= 0.0
        self._coeff_vy_ur= 1/3
        self._coeff_vy_ul= 1/3
        self._coeff_vy_md=-2/3
        self.path_length = 0.0   # 累计走过的总路程（米）

        # === 新增：里程计推算的航向（互补滤波用） ===
        self.yaw_odo = 0.0          # 从轮速推算的航向
        self.omega_odo = 0.0        # 从轮速推算的角速度
        self.IMU_YAW_WEIGHT = 0.97  # 互补滤波权重（越接近1越信任IMU）

    def set_active(self, flag): self._active = flag
    def pause(self): self._paused = True
    def resume(self): self._paused = False
    def reset_pose(self, x=0.0, y=0.0):
        self.x=x; self.y=y
        self.yaw_odo = 0.0

    def update(self, wheel_speeds, yaw_rad, dt):
        if not self._active or self._paused or dt<=0: return
        a=self.lpf_alpha
        for i in range(3):
            self._filt_speeds[i] = a*self._filt_speeds[i] + (1-a)*wheel_speeds[i]
        v_ur=self._filt_speeds[0]*self.wheelR
        v_ul=self._filt_speeds[1]*self.wheelR
        v_md=self._filt_speeds[2]*self.wheelR
        vx = self._coeff_vx_ur*v_ur + self._coeff_vx_ul*v_ul + self._coeff_vx_md*v_md
        vy = self._coeff_vy_ur*v_ur + self._coeff_vy_ul*v_ul + self._coeff_vy_md*v_md
        self.vx_body=vx; self.vy_body=vy

        # === 新增：从轮速推算 ω（三全向轮正运动学） ===
        # ω = (V_UR - V_UL) / (√3 * L)
        self.omega_odo = (v_ur - v_ul) / (1.73205 * self.L)
        # 里程计航向积分
        self.yaw_odo += self.omega_odo * dt

        if math.sqrt(vx*vx+vy*vy) < self.min_vel: return

        # === 改进：互补滤波融合 IMU yaw 和 里程计航向 ===
        # IMU 短期准（无噪声），里程计长期稳（无漂移）
        imu_yaw_deg = math.degrees(yaw_rad) if abs(yaw_rad) < 6.28 else 0
        yaw_fused = self.IMU_YAW_WEIGHT * imu_yaw_deg + (1 - self.IMU_YAW_WEIGHT) * self.yaw_odo

        cos_h=math.cos(math.radians(yaw_fused))
        sin_h=math.sin(math.radians(yaw_fused))
        vx_w = vx*cos_h - vy*sin_h
        vy_w = vx*sin_h + vy*cos_h
        self.x += vx_w*dt
        self.y += vy_w*dt
        # 计算本周期车体速度的合成大小（标量）
        speed_now = math.sqrt(self.vx_body**2 + self.vy_body**2)
        self.path_length += speed_now * dt