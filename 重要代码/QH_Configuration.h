#ifndef QH_CONFIGURATION_H
#define QH_CONFIGURATION_H

#include <Arduino.h>

// ============================================================
//  DronePolargraph 无人机蜘蛛绘图机 配置文件
// ============================================================
//  机械结构（新几何）：
//
//    左固定点A ●───────────ANCHOR_SEP───────────● 右固定点B
//              \                                /
//               \  L1                        L2/
//                \                          /
//         ●──────●──────●  ← 笔装置（电机+笔在同一板子上）
//        左电机   笔   右电机
//
//  原点 = 画布中心（笔初始位置），X向右为正，Y向上为正
//  固定点在笔初始位置上方 INITIAL_H 处
// ============================================================

#define XY  2
#define XYZ 3
#define X_AXIS 0
#define Y_AXIS 1
#define Z_AXIS 2

// ---------- 串口 ----------
#define BAUDRATE  115200

// ---------- L298N 电机驱动引脚 ----------
// 左电机 M1（已实测验证）
#define M1_IN1      2
#define M1_IN2      3
#define M1_ENA      9     // PWM

// 右电机 M2
#define M2_IN3      4
#define M2_IN4      5
#define M2_ENB      10    // PWM

// 舵机（抬笔/落笔）
#define SERVO_PIN   6

// ---------- 舵机角度 ----------
#define PEN_UP_ANGLE    90
#define PEN_DOWN_ANGLE  45

// ---------- DC 电机收线/放线方向（左右电机方向不同！）----------
// 左电机 M1 — 放线=IN1高IN2低, 收线=IN1低IN2高
#define M1_WIND_IN1    LOW
#define M1_WIND_IN2    HIGH
#define M1_UNWIND_IN1  HIGH
#define M1_UNWIND_IN2  LOW
// 右电机 M2 — 放线=IN3高IN4低, 收线=IN3低IN4高（实测修正）
#define M2_WIND_IN3    LOW
#define M2_WIND_IN4    HIGH
#define M2_UNWIND_IN3  HIGH
#define M2_UNWIND_IN4  LOW

// ---------- DC 电机速度 (实测 @ duty=200, 固定占空比模式) ----------
//   收线 50.0 mm/s, 放线 66.7 mm/s @ duty=200
//   速度与占空比成正比: v = SPEED_AT_FULL * (duty / FULL_DUTY)
#define WIND_SPEED_AT_FULL   0.050000f  // 收线速度 @ duty=200 (m/s)
#define UNWIND_SPEED_AT_FULL 0.066667f  // 放线速度 @ duty=200 (m/s)
#define FULL_DUTY            200        // 满速占空比
// 最小有效占空比（低于此值电机可能不转）
#define MIN_DUTY        30
// 最小移动量 (mm)，小于此值跳过
#define MIN_MOVE_MM     0.1f
// 调试开关：设为 1 会在串口打印电机运动详情
#define DEBUG_MOTOR     1
// ★ 左右电机独立校准系数（实测后填入）
//    >1.0 = 实际比模型快, <1.0 = 实际比模型慢
#define M1_FACTOR       1.00f
#define M2_FACTOR       1.00f

// ---------- 圆弧插补精度 ----------
#define MM_PER_ARC_SEGMENT  1
#define N_ARC_CORRECTION    25

// ---------- 几何参数 ----------
#define MOTOR_SEP           350     // 两电机在板子上的水平距离 mm
#define ANCHOR_SEP          900     // 两固定点水平距离 mm
#define INITIAL_H           290.5f  // 笔到固定点的初始垂直距离 mm

// ---------- 坐标系边界（原点=画布中心）----------
// ★ Y轴安全区：Y≤0 避免近锚点奇异 → 光栅扫描从Y=0向下
#define X_MAX_POS     200
#define X_MIN_POS    -200
#define Y_MIN_POS     0
#define Y_MAX_POS    -450

// ---------- 数学宏 ----------
#define M_PI        3.14159265358979323846f
#define RADIANS(d)  ((d) * M_PI / 180.0f)
#define ATAN2(y,x)  atan2f((y),(x))
#define SQRT(x)     sqrtf(x)
#define HYPOT2(x,y) (sq(x)+sq(y))
#define HYPOT(x,y)  SQRT(HYPOT2(x,y))

// ---------- 外部变量声明 ----------
extern String gcode_command;
extern float  destination[XYZ];
extern float  current_position[XYZ];
extern float  current_L1_mm, current_L2_mm;

#endif
