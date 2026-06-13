# config.py

# --- 控制周期 ---
DELTA_T = 0.005
ALPHA = 0.5
CONTROL_PERIOD_MS = 50

# --- IMU 参数 ---
KP_IMU = 2.0
KI_IMU = 0.005
IMU_INTEGRAL_LIMIT = 100.0
GYRO_DPS_PER_LSB = 0.07
ACC_G_PER_LSB = 8.0 / 4096.0
DEAD_ZONE_THRESHOLD = 0.1

# --- 底盘几何 ---
L = 0.072
WHEEL_R = 0.035   # 或 0.0265
COS60 = 0.5
COS30 = 0.8660254

# ================= 每个轮子独立标定参数 =================
# 使用前需要实际标定：
#   静摩擦补偿 = 让轮子刚好开始转的最小PWM
#   动态增益   = 目标转速(rad/s) / PWM
MOTOR_CALIB = {
    "UR": {"static_comp": 850, "dyn_gain": 110},
    "UL": {"static_comp": 640, "dyn_gain": 41},
    "MD": {"static_comp": 750, "dyn_gain": 100},
}

# 全局前馈增益系数（不改每个轮子，整体缩放）
DYN_GAIN_SCALE = 4.0

# --- 单轮 PID（前馈给够基础，PID微调） ---
MOTOR_KP = 1.4
MOTOR_KI = 0.15
MOTOR_KD = 0.188
MOTOR_OUTPUT_LIMIT = (-10000, 10000)

# --- 前馈平滑（快速响应切换） ---
STATIC_FRICTION_COMP = 2000   # 兼容旧代码，实际使用 MOTOR_CALIB
DYNAMIC_GAIN = 60
FEEDFORWARD_SMOOTH = 0.8

# ================= 梯形加减速 =================
MAX_ACCEL = 0.5      # 最大加速度 m/s²
MAX_ACCEL_OMEGA = 1.5  # 最大角加速度 rad/s²

# --- 里程计 ---
MIN_SPEED_FOR_ODOM = 0.005
WHEEL_SPEED_LPF = 0.8

# --- 角度环 PID（航向保持用） ---
YAW_KP = 3.7; YAW_KI = 0.6; YAW_KD = 0.5
YAW_OUTPUT_LIMIT = (-3.0, 3.0)
HDG_KP = 0.15; HDG_KI = 0.01; HDG_KD = 0.3
HDG_OUTPUT_LIMIT = (-3.0, 3.0)

# --- 角速度内环PID（调这个！） ---
HDG_OMEGA_KP = 0.25
HDG_OMEGA_KI = 0.007
HDG_OMEGA_KD = 0.02

# --- 动作参数 ---
ROT_GAIN = -1.0
FAST_OMEGA = 6.0
DECEL_THRESH = 20.0
MIN_OMEGA = 1.8
TOLERANCE_DEG = 3.0
PID_ENTER_THRESH = 30.0  #只有角度误差 小于 这个值时，代码才会用  
ROTATE_TIMEOUT = 2.0
MAX_SPEED = 0.6
DECEL_DIST = 0.3
MIN_SPEED = 0.3
DIST_TOLERANCE = 0.03
MOVE_TIMEOUT = 10.0
