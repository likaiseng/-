# control.py — 原始稳定版，仅包含常用任务类（已删除所有 debug_uart 依赖）

import math
import time
import config

# ============== PID 类 ==============
class IncrementalPID:
    def __init__(self, kp, ki, kd, setpoint=0, output_limit=(-10000, 10000)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limit = output_limit
        self._prev_error = 0
        self._prev_prev_error = 0
        self._output = 0

    def update(self, cv, dt):
        if dt <= 0:
            return self._output
        e = self.setpoint - cv
        delta = (self.kp * (e - self._prev_error) +
                 self.ki * e * dt +
                 self.kd * (e - 2 * self._prev_error + self._prev_prev_error) / dt)
        self._output += delta
        lo, hi = self.output_limit
        if self._output < lo:
            self._output = lo
        elif self._output > hi:
            self._output = hi
        self._prev_prev_error = self._prev_error
        self._prev_error = e
        return self._output

    def set_setpoint(self, sp):
        self.setpoint = sp

    def reset(self):
        self._prev_error = 0
        self._prev_prev_error = 0
        self._output = 0


class PositionPID:
    def __init__(self, kp, ki, kd, setpoint=0, output_limit=(-2, 2)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.setpoint = setpoint
        self.output_limit = output_limit
        self._prev_error = 0
        self._integral = 0

    def update(self, cv, dt, integral_sep_threshold=30):
        e = self.setpoint - cv
        while e > 180:
            e -= 360
        while e < -180:
            e += 360
        p_out = self.kp * e
        if abs(e) < integral_sep_threshold:
            self._integral += e * dt
            self._integral = max(-0.5, min(0.5, self._integral))
        else:
            self._integral = 0
        i_out = self.ki * self._integral
        d_out = self.kd * (e - self._prev_error) / dt if dt > 0 else 0
        out = p_out + i_out + d_out
        lo, hi = self.output_limit
        if out < lo:
            out = lo
        elif out > hi:
            out = hi
        self._prev_error = e
        return out

    def set_setpoint(self, sp):
        self.setpoint = sp

    def reset(self):
        self._integral = 0
        self._prev_error = 0


class OmegaPID:
    def __init__(self, kp=0.8, ki=0.0, kd=0.0, output_limit=(-2.0, 2.0)):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_limit = output_limit
        self._integral = 0.0
        self._prev_error = 0.0

    def update(self, target_omega, actual_omega, dt):
        if dt <= 0: return 0.0
        error = target_omega - actual_omega
        p_out = self.kp * error
        self._integral += error * dt
        i_out = self.ki * self._integral
        d_out = self.kd * (error - self._prev_error) / dt
        out = p_out + i_out + d_out
        lo, hi = self.output_limit
        if out < lo: out = lo
        elif out > hi: out = hi
        self._prev_error = error
        return out

    def reset(self):
        self._integral = 0.0
        self._prev_error = 0.0


# ============== 底盘控制器 ==============
class ChassisController:
    def __init__(self, motor_ur, motor_ul, motor_md):
        self.motor_ur = motor_ur
        self.motor_ul = motor_ul
        self.motor_md = motor_md
        self.motors = [motor_ur, motor_ul, motor_md]
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_omega = 0.0
        self._ff_prev = [0.0, 0.0, 0.0]

    def init_pids(self):
        for m in self.motors:
            m.set_pid(IncrementalPID(config.KP_M, config.KI_M, config.KD_M,
                                     output_limit=config.MOTOR_OUTPUT_LIMIT))
            m.set_feedforward(0)
            m.reset_pid()
            m.set_target(0.0)

    def stop(self):
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_omega = 0.0
        for m in self.motors:
            m.stop()

    def stop_and_reset(self):
        self.stop()
        for i in range(3):
            self._ff_prev[i] = 0.0
        for m in self.motors:
            if m.pid:
                m.pid.reset()
            m.set_feedforward(0)

    def update_all(self, dt):
        for m in self.motors:
            m.update_speed_and_control(dt)
        self._set_chassis_velocity(self.cmd_vx, self.cmd_vy, self.cmd_omega)

    def get_wheel_speeds(self):
        return [self.motor_ur.current_speed,
                self.motor_ul.current_speed,
                self.motor_md.current_speed]

    def _inverse_kinematics(self, vx, vy, omega):
        L = config.L
        V_MD = -vy + L * omega
        V_UL = vy * config.COS60 - vx * config.COS30 + L * omega
        V_UR = vy * config.COS60 + vx * config.COS30 + L * omega
        return V_MD, V_UL, V_UR

    def _nonlinear_feedforward(self, target_speed):
        if abs(target_speed) < 1e-6:
            return 0.0
        sign = 1 if target_speed >= 0 else -1
        DEAD_ZONE_COMP = 900
        dyn_feed = config.DYNAMIC_GAIN * target_speed
        return DEAD_ZONE_COMP * sign + dyn_feed

    def _set_chassis_velocity(self, vx, vy, omega):
        wr = config.WHEEL_R
        V_MD, V_UL, V_UR = self._inverse_kinematics(vx, vy, omega)
        tgt_md = V_MD / wr
        tgt_ul = V_UL / wr
        tgt_ur = V_UR / wr
        self.motor_md.set_target(tgt_md)
        self.motor_ul.set_target(tgt_ul)
        self.motor_ur.set_target(tgt_ur)

        raw = [self._nonlinear_feedforward(tgt_md),
               self._nonlinear_feedforward(tgt_ul),
               self._nonlinear_feedforward(tgt_ur)]
        alpha = config.FEEDFORWARD_SMOOTH
        max_delta = 300
        for i in range(3):
            if self._ff_prev[i] != 0.0:
                delta = raw[i] - self._ff_prev[i]
                if abs(delta) > max_delta:
                    raw[i] = self._ff_prev[i] + (max_delta * (1 if delta > 0 else -1))
            self._ff_prev[i] = alpha * self._ff_prev[i] + (1 - alpha) * raw[i]

        def clamp(v):
            return int(max(-10000, min(10000, v)))
        self.motor_md.set_feedforward(clamp(self._ff_prev[0]))
        self.motor_ul.set_feedforward(clamp(self._ff_prev[1]))
        self.motor_ur.set_feedforward(clamp(self._ff_prev[2]))


# ============== 角度工具函数 ==============
def normalize_angle(angle):
    while angle > 180:
        angle -= 360
    while angle < -180:
        angle += 360
    return angle

def angle_diff(target, current):
    diff = target - current
    while diff > 180:
        diff -= 360
    while diff < -180:
        diff += 360
    return diff

# ============== PID 实例 ==============
_heading_pid = PositionPID(config.HDG_KP, config.HDG_KI, config.HDG_KD,
                           output_limit=config.HDG_OUTPUT_LIMIT)
_yaw_pid = PositionPID(config.YAW_KP, config.YAW_KI, config.YAW_KD,
                       output_limit=config.YAW_OUTPUT_LIMIT)

_omega_pid = OmegaPID(kp=0.22, ki=0.001, kd=0.01, output_limit=(-2.5, 2.5))


# ============== 任务类 ==============
class SearchTargetTask:
    def __init__(self, search_omega=2.0, timeout=30):
        self.search_omega = search_omega
        self.timeout = timeout
        self._start_time = time.ticks_ms()
        self._done = False
    

    def update(self, chassis, vis_data, dt):
        if self._done:
            return True
        if time.ticks_diff(time.ticks_ms(), self._start_time) > self.timeout * 1000:
            chassis.stop()
            self._done = True
            return "FAIL"
            return True
        if not (vis_data["valid"] and vis_data["confidence"] > 0.8):
            chassis.cmd_vx = 0.0
            chassis.cmd_vy = 0.0
            chassis.cmd_omega = self.search_omega
            return False
        else:
            chassis.stop()
            self._done = True
            return True

    def is_done(self):
        return self._done


class AlignToTargetTask:
    """
    视觉对准任务（串级PID：外环角度PD + 内环角速度P）
    """
    def __init__(self, K=0.006, Kd=0.06, max_omega=1.0,
                 dead_zone=12, confirm_frames=15, timeout=30):
        self.K = K
        self.Kd = Kd
        self.max_omega = max_omega
        self.dead_zone = dead_zone
        self.confirm_frames = confirm_frames
        self.timeout = timeout

        self.state = "WAIT"
        self._start_time = time.ticks_ms()
        self._done = False
        self._in_dead_cnt = 0
        self._count = 0
        self._lost_start_time = None
        self._last_known_omega = 0.0
        self._last_offset = 0

        # 角速度内环PID（kp 较小，提供阻尼）
        self._omega_pid = OmegaPID(kp=0.005, ki=0.0001, kd=0.03,
                                   output_limit=(-self.max_omega, self.max_omega))

    def _log(self, msg):
        pass  # 已移除 debug_uart，仅保留方法定义避免报错

    def update(self, imu, chassis, vis_data, dt):
        if self._done:
            return True
        if time.ticks_diff(time.ticks_ms(), self._start_time) > self.timeout * 1000:
            chassis.stop()
            self._done = True
            return True

        self._count += 1
        target_valid = vis_data["valid"] and vis_data["confidence"] > 0.3

        if self.state == "WAIT":
            if not target_valid:
                chassis.cmd_vx = 0.0
                chassis.cmd_vy = 0.0
                chassis.cmd_omega = 0.0
                return False
            if vis_data["confidence"] > 0.95:
                self.state = "ALIGN"
                self._last_offset = vis_data["offset"]
                self._omega_pid.reset()
            else:
                chassis.cmd_omega = 0.0
                return False

        if not target_valid:
            if self._lost_start_time is None:
                self._lost_start_time = time.ticks_ms()
                self._last_known_omega = chassis.cmd_omega
            elif time.ticks_diff(time.ticks_ms(), self._lost_start_time) > 200:
                chassis.stop()
                self._done = True
                return True
            chassis.cmd_vx = 0.0
            chassis.cmd_vy = 0.0
            chassis.cmd_omega = self._last_known_omega
            return False
        else:
            self._lost_start_time = None

        offset = vis_data["offset"]    # 已减 33 校准后的值

        # 死区判断
        if abs(offset) < self.dead_zone:
            self._in_dead_cnt += 1
            chassis.stop_and_reset()
            if self._in_dead_cnt >= self.confirm_frames:
                self._done = True
                return True
            return False
        else:
            self._in_dead_cnt = 0

        # ---- 串级PID控制 ----
        d_offset = (offset - self._last_offset) / dt if dt > 0 else 0
        self._last_offset = offset

        # 外环：PD 计算期望角速度
        target_omega = -offset * self.K - self.Kd * d_offset
        if target_omega > self.max_omega:
            target_omega = self.max_omega
        elif target_omega < -self.max_omega:
            target_omega = -self.max_omega

        # 内环：角速度跟随（只用 P）
        actual_omega = imu.gyro_z
        final_omega = self._omega_pid.update(target_omega, actual_omega, dt)

        # 输出
        chassis.cmd_omega = final_omega
        chassis.cmd_vx = 0.0
        chassis.cmd_vy = 0.0

        # 调试输出全部去掉
        return False

    def is_done(self):
        return self._done



class MoveTask:
    def __init__(self, distance=0.5, max_speed=0.4, decel_dist=0.2,
                 min_speed=0.1, tolerance=0.05, timeout=10):
        self.distance = distance
        self.max_speed = max_speed
        self.decel_dist = decel_dist
        self.min_speed = min_speed
        self.tolerance = tolerance
        self.timeout = timeout
        self._start_x = None
        self._start_y = None
        self._start_time = None
        self._heading = None
        self._done = False

    def start(self, odo, current_yaw):
        self._start_x = odo.x
        self._start_y = odo.y
        self._heading = current_yaw
        self._start_time = time.ticks_ms()
        _heading_pid.reset()
        _omega_pid.reset()
        _heading_pid.set_setpoint(current_yaw)
        self._done = False

    def update(self, imu, chassis, odo, dt):
        if self._done:
            return True
        if self._start_x is None:
            return False
        if time.ticks_diff(time.ticks_ms(), self._start_time) > self.timeout * 1000:
            chassis.stop()
            self._done = True
            return True
        # 串级PID航向保持
        target_omega = _heading_pid.update(imu.yaw, dt)
        actual_omega = imu.gyro_z
        final_omega = _omega_pid.update(target_omega, actual_omega, dt)
        chassis.cmd_omega = final_omega * config.ROT_GAIN        
        dx = odo.x - self._start_x
        dy = odo.y - self._start_y
        moved = math.sqrt(dx*dx + dy*dy)
        err = abs(self.distance) - moved
        if err <= self.tolerance:
            chassis.stop()
            self._done = True
            return True
        sign = 1 if self.distance >= 0 else -1
        if err > self.decel_dist:
            spd = sign * self.max_speed
        else:
            ratio = err / self.decel_dist
            spd = sign * (self.min_speed + (self.max_speed - self.min_speed) * ratio)
        chassis.cmd_vx = spd
        chassis.cmd_vy = 0.0
        return False

    def is_done(self):
        return self._done


class RotationTask:
    def __init__(self, target_yaw, fast_omega=None, decel_thresh=None,
                 min_omega=None, tolerance=None, pid_enter=None):
        self.target = normalize_angle(target_yaw)
        self.fast_omega = fast_omega if fast_omega is not None else config.FAST_OMEGA
        self.decel_thresh = decel_thresh if decel_thresh is not None else config.DECEL_THRESH
        self.min_omega = min_omega if min_omega is not None else config.MIN_OMEGA
        self.tolerance = tolerance if tolerance is not None else config.TOLERANCE_DEG
        self.pid_enter = pid_enter if pid_enter is not None else config.PID_ENTER_THRESH
        self._done = False

        # 私有PID实例（不依赖全局变量，避免污染）
        self._yaw_pid = PositionPID(config.YAW_KP, config.YAW_KI, config.YAW_KD,
                                    output_limit=config.YAW_OUTPUT_LIMIT)
        self._omega_pid = OmegaPID(kp=0.2, ki=0.05, kd=0.37,
                                   output_limit=(-3.5, 3.5))
        self._yaw_pid.set_setpoint(self.target)
        self._omega_pid.reset()

    def update(self, imu, chassis, dt):
        if self._done:
            return True
        yaw = imu.yaw
        diff = angle_diff(self.target, yaw)

        if abs(diff) > self.decel_thresh:
            raw = self.fast_omega if diff > 0 else -self.fast_omega
        elif abs(diff) > self.pid_enter:
            ratio = (abs(diff) - self.pid_enter) / (self.decel_thresh - self.pid_enter)
            raw = self.min_omega + (self.fast_omega - self.min_omega) * ratio
            raw = raw if diff > 0 else -raw
        else:
            tgt_omega = self._yaw_pid.update(yaw, dt)
            actual_omega = imu.gyro_z
            raw = self._omega_pid.update(tgt_omega, actual_omega, dt)
            if abs(raw) < self.min_omega and abs(diff) > 0.5:
                raw = self.min_omega if diff > 0 else -self.min_omega

        chassis.cmd_vx = 0.0
        chassis.cmd_vy = 0.0
        chassis.cmd_omega = raw * config.ROT_GAIN

        if abs(diff) < self.tolerance:
            chassis.stop()
            self._done = True
            return True
        return False

    def is_done(self):
        return self._done


class VisualApproachTask:
    def __init__(self, forward_speed=0.35, visual_gain=0.003,
                 target_cy=176, offset_dead_zone=10, timeout=8, sign=-1):
        self.forward_speed = forward_speed
        self.visual_gain = visual_gain
        self.target_cy = target_cy
        self.offset_dead_zone = offset_dead_zone
        self.timeout = timeout
        self.sign = sign
        self._start_time = None
        self._done = False
        self._heading_locked = False
        self._omega_pid = OmegaPID(kp=0.3, ki=0.001, kd=0.002,
                                   output_limit=(-1.5, 1.5))

    def start(self):
        self._start_time = time.ticks_ms()
        self._done = False
        self._heading_locked = False

    def update(self, imu, chassis, dt, vis_data):
        if self._done:
            return True
        if self._start_time is None:
            return False
        if time.ticks_diff(time.ticks_ms(), self._start_time) > self.timeout * 1000:
            chassis.stop()
            self._done = True
            return True

        # 航向锁定（第一次 update 时锁定初始航向）
        if not self._heading_locked:
            _heading_pid.reset()
            _heading_pid.set_setpoint(imu.yaw)
            self._heading_locked = True

        if not vis_data["valid"] or vis_data["confidence"] < 0.5:
            chassis.stop()
            return False

        center_y = vis_data["area"]
        offset = vis_data["offset"]

        if center_y >= self.target_cy:
            chassis.stop()
            self._done = True
            return True

        target_omega = _heading_pid.update(imu.yaw, dt)
        actual_omega = imu.gyro_z
        final_omega = self._omega_pid.update(target_omega, actual_omega, dt)
        chassis.cmd_omega = final_omega * config.ROT_GAIN

        if abs(offset) > self.offset_dead_zone:
            correction = self.sign * offset * self.visual_gain
            chassis.cmd_omega += correction

        chassis.cmd_vx = self.forward_speed
        chassis.cmd_vy = 0.0

        return False

    def is_done(self):
        return self._done


class VisualStrafeTask:
    def __init__(self, strafe_gain=0.02, offset_dead_zone=5,
                 confirm_frames=8, max_vy=0.2, timeout=10):
        self.strafe_gain = strafe_gain
        self.offset_dead_zone = offset_dead_zone
        self.confirm_frames = confirm_frames
        self.max_vy = max_vy
        self.timeout = timeout
        self._start_time = None
        self._done = False
        self._stable_cnt = 0
        self._heading_locked = False

        self._heading_pid = PositionPID(
            config.HDG_KP, config.HDG_KI, config.HDG_KD,
            output_limit=config.HDG_OUTPUT_LIMIT
        )
        self._omega_pid = OmegaPID(
            kp=0.007, ki=0.0007, kd=0.2,
            output_limit=(-1.3, 1.3)
        )

    def start(self):
        self._start_time = time.ticks_ms()
        self._done = False
        self._stable_cnt = 0
        self._heading_locked = False

    def update(self, imu, chassis, dt, vis_data):
        if self._done:
            return True
        if self._start_time is None:
            return False
        if time.ticks_diff(time.ticks_ms(), self._start_time) > self.timeout * 1000:
            chassis.stop()
            self._done = True
            return True

        if not self._heading_locked:
            self._heading_pid.reset()
            self._heading_pid.set_setpoint(imu.yaw)
            self._omega_pid.reset()
            self._heading_locked = True

        if not vis_data["valid"] or vis_data["confidence"] < 0.5:
            chassis.stop()
            return False

        offset = -vis_data["offset"]

        target_omega = self._heading_pid.update(imu.yaw, dt)
        actual_omega = imu.gyro_z
        final_omega = self._omega_pid.update(target_omega, actual_omega, dt)
        chassis.cmd_omega = final_omega * config.ROT_GAIN

        if abs(offset) < self.offset_dead_zone:
            self._stable_cnt += 1
            if self._stable_cnt >= self.confirm_frames:
                chassis.stop()
                self._done = True
                return True
            vy = 0.0
        else:
            self._stable_cnt = 0
            vy = -offset * self.strafe_gain
            if vy > self.max_vy: vy = self.max_vy
            elif vy < -self.max_vy: vy = -self.max_vy

        chassis.cmd_vx = 0.0
        chassis.cmd_vy = vy

        return False

    def is_done(self):
        return self._done


class PreciseSteppingAlignTask:
    def __init__(self, step_angle=2.0, dead_zone=10,
                 stable_frames=8, max_iter=20, timeout=15):
        self.step_angle = step_angle
        self.dead_zone = dead_zone
        self.stable_frames = stable_frames
        self.max_iter = max_iter
        self.timeout = timeout

        self._state = "WAIT_VIS"
        self._done = False
        self._iter_count = 0
        self._stable_count = 0
        self._start_time = None
        self._rot_task = None
        self._target_yaw = 0.0

    def start(self, imu_yaw):
        self._state = "WAIT_VIS"
        self._done = False
        self._iter_count = 0
        self._stable_count = 0
        self._start_time = time.ticks_ms()
        self._rot_task = None

    def update(self, imu, chassis, dt, vis_data):
        now = time.ticks_ms()
        if self._done:
            return True
        if self._start_time is None:
            return False
        elapsed = time.ticks_diff(now, self._start_time) / 1000.0
        if elapsed > self.timeout:
            chassis.stop()
            self._done = True
            return True

        if self._state == "WAIT_VIS":
            if vis_data["valid"] and vis_data["confidence"] > 0.8:
                self._state = "CHECK"
            return False

        elif self._state == "CHECK":
            if not (vis_data["valid"] and vis_data["confidence"] > 0.8):
                self._state = "WAIT_VIS"
                return False

            offset = vis_data["offset"]
            if abs(offset) < self.dead_zone:
                self._stable_count += 1
                if self._stable_count >= self.stable_frames:
                    chassis.stop()
                    self._done = True
                    return True
                return False
            else:
                self._stable_count = 0
                self._iter_count += 1
                if self._iter_count > self.max_iter:
                    chassis.stop()
                    self._done = True
                    return True
                sign = 1 if offset > 0 else -1
                delta = self.step_angle * sign
                self._target_yaw = imu.yaw + delta
                while self._target_yaw > 180: self._target_yaw -= 360
                while self._target_yaw < -180: self._target_yaw += 360

                self._rot_task = RotationTask(
                    target_yaw=self._target_yaw,
                    fast_omega=0.35, decel_thresh=15.0,
                    min_omega=0.3, tolerance=2.0, pid_enter=10.0
                )
                self._state = "ROTATE"
                return False

        elif self._state == "ROTATE":
            if self._rot_task.is_done():
                chassis.stop()
                self._rot_task = None
                self._state = "SETTLE"
                self._stable_count = 0
                return False
            self._rot_task.update(imu, chassis, dt)
            return False

        elif self._state == "SETTLE":
            self._state = "CHECK"
            return False

        return False

    def is_done(self):
        return self._done


class StepStrafeTask:
    def __init__(self, step_time=0.3, step_vy=0.08, dead_zone=15,
                 stable_frames=5, max_steps=20, timeout=15):
        self.step_time = step_time
        self.step_vy = step_vy
        self.dead_zone = dead_zone
        self.stable_frames = stable_frames
        self.max_steps = max_steps
        self.timeout = timeout
        self._state = "CHECK"
        self._done = False
        self.success = False
        self._step_count = 0
        self._stable_count = 0
        self._move_start_time = 0
        self._move_direction = 0
        self._start_time = None

    def start(self, *args, **kwargs):
        self._state = "CHECK"
        self._done = False
        self.success = False
        self._step_count = 0
        self._stable_count = 0
        self._start_time = time.ticks_ms()
        print("StepStrafeTask started")

    def update(self, imu, chassis, dt, vis_data):
        now = time.ticks_ms()
        if self._done:
            return True
        if self._start_time is None:
            return False
        if time.ticks_diff(now, self._start_time) > self.timeout * 1000:
            chassis.stop()
            self._done = True
            return True

        if self._state == "CHECK":
            if not vis_data["valid"] or vis_data["confidence"] < 0.5:
                chassis.stop()
                return False

            offset = vis_data["offset"]

            if abs(offset) < self.dead_zone:
                self._stable_count += 1
                if self._stable_count >= self.stable_frames:
                    chassis.stop()
                    self._done = True
                    self.success = True
                    return True
                return False
            else:
                self._stable_count = 0
                self._step_count += 1
                if self._step_count > self.max_steps:
                    chassis.stop()
                    self._done = True
                    self.success = True
                    return True
                self._move_direction = 1 if offset > 0 else -1
                self._move_start_time = time.ticks_ms()
                self._state = "MOVE"
                return False

        elif self._state == "MOVE":
            move_elapsed = time.ticks_diff(time.ticks_ms(), self._move_start_time) / 1000.0
            if move_elapsed >= self.step_time:
                chassis.stop()
                self._state = "SETTLE"
                return False
            vy = -self.step_vy * self._move_direction
            chassis.cmd_vx = 0.0
            chassis.cmd_vy = vy
            chassis.cmd_omega = 0.0
            return False

        elif self._state == "SETTLE":
            settle_elapsed = time.ticks_diff(time.ticks_ms(), self._move_start_time) / 1000.0
            if settle_elapsed >= (self.step_time + 0.3):
                self._state = "CHECK"
            return False

        return False

    def is_done(self):
        return self._done
    



class CircleToAngleTask:
    """
    开环圆周运动，到达绝对目标航向后停止。
    直接使用绝对航向误差控制方向，永不绕大圈。
    """
    def __init__(self, vx=0.084, vy=0.3322, omega=1.3,
                 target_abs=0, tolerance=3.0, decel_angle=20.0, timeout=10):
        self.vx = vx
        self.vy = vy
        self.omega = omega
        self.target_abs = normalize_angle(target_abs)
        self.tolerance = tolerance
        self.decel_angle = decel_angle
        self.timeout = timeout
        self._start_time = None
        self._done = False

    def start(self, *args, **kwargs):
        self._start_time = time.ticks_ms()
        self._done = False

    def update(self, imu, chassis, dt):
        if self._done:
            return True
        if self._start_time is None:
            return False
        if time.ticks_diff(time.ticks_ms(), self._start_time) > self.timeout * 1000:
            chassis.stop()
            self._done = True
            return True

        # 直接计算绝对航向误差（最短路径）
        yaw_error = angle_diff(self.target_abs, imu.yaw)

        if abs(yaw_error) < self.tolerance:
            chassis.stop()
            self._done = True
            return True

        # 减速逻辑（等比例降低所有速度）
        remaining = abs(yaw_error)
        if remaining < self.decel_angle:
            factor = max(0.05, remaining / self.decel_angle)
            current_vx = self.vx * factor
            current_vy = self.vy * factor
            current_omega = self.omega * factor
        else:
            current_vx = self.vx
            current_vy = self.vy
            current_omega = self.omega

        # omega方向：误差为正（目标>当前），应逆时针转，omega正；反之负
        if yaw_error < 0:
            current_omega = -current_omega

        chassis.cmd_vx = current_vx
        chassis.cmd_vy = current_vy
        chassis.cmd_omega = current_omega * config.ROT_GAIN
        return False

    def is_done(self):
        return self._done
    
    
class PushCountTask:
    """标记一次成功的推球完成，触发计数"""
    def __init__(self):
        self._done = False
    def update(self, imu=None, chassis=None, dt=0):
        return True   # 立即完成
    def is_done(self):
        return self._done
    def start(self):
        pass

