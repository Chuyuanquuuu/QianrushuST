#include "QHDCMotor.h"

float current_L1_mm = 0.0f;
float current_L2_mm = 0.0f;


void dc_motor_init() {
  pinMode(M1_IN1, OUTPUT);
  pinMode(M1_IN2, OUTPUT);
  pinMode(M1_ENA, OUTPUT);
  pinMode(M2_IN3, OUTPUT);
  pinMode(M2_IN4, OUTPUT);
  pinMode(M2_ENB, OUTPUT);

  // 全部拉低，电机停止
  digitalWrite(M1_IN1, LOW);
  digitalWrite(M1_IN2, LOW);
  digitalWrite(M2_IN3, LOW);
  digitalWrite(M2_IN4, LOW);
  analogWrite(M1_ENA, 0);
  analogWrite(M2_ENB, 0);

  // 初始绳长：sqrt(275² + 290.5²) ≈ 400mm
  current_L1_mm = 400.0f;
  current_L2_mm = 400.0f;
}

// ============================================================
//  IK 逆运动学：XY 坐标 → 绳长 (mm)
// ============================================================
void IK(float x, float y, float &L1_mm, float &L2_mm) {
  float motor_offset = MOTOR_SEP / 2.0f;
  float anchor_x     = ANCHOR_SEP / 2.0f;
  float anchor_y     = (float)INITIAL_H;

  // 左电机位置 = (x - motor_offset, y)
  // 左固定点   = (-anchor_x, anchor_y)
  float dx1 = (x - motor_offset) - (-anchor_x);
  float dy1 = y - anchor_y;
  L1_mm = sqrtf(dx1 * dx1 + dy1 * dy1);

  // 右电机位置 = (x + motor_offset, y)
  // 右固定点   = (anchor_x, anchor_y)
  float dx2 = (x + motor_offset) - anchor_x;
  float dy2 = y - anchor_y;
  L2_mm = sqrtf(dx2 * dx2 + dy2 * dy2);
}

// ============================================================
//  左电机 M1 — 放线=IN1高IN2低, 收线=IN1低IN2高
// ============================================================
static void set_motor_m1(bool is_wind, uint8_t duty) {
  if (is_wind) {
    digitalWrite(M1_IN1, M1_WIND_IN1);
    digitalWrite(M1_IN2, M1_WIND_IN2);
  } else {
    digitalWrite(M1_IN1, M1_UNWIND_IN1);
    digitalWrite(M1_IN2, M1_UNWIND_IN2);
  }
  analogWrite(M1_ENA, duty);
}

static void stop_motor_m1() {
  digitalWrite(M1_IN1, LOW);
  digitalWrite(M1_IN2, LOW);
  analogWrite(M1_ENA, 0);
}

// ============================================================
//  右电机 M2 — 放线=IN3低IN4高, 收线=IN3高IN4低
// ============================================================
static void set_motor_m2(bool is_wind, uint8_t duty) {
  if (is_wind) {
    digitalWrite(M2_IN3, M2_WIND_IN3);
    digitalWrite(M2_IN4, M2_WIND_IN4);
  } else {
    digitalWrite(M2_IN3, M2_UNWIND_IN3);
    digitalWrite(M2_IN4, M2_UNWIND_IN4);
  }
  analogWrite(M2_ENB, duty);
}

static void stop_motor_m2() {
  digitalWrite(M2_IN3, LOW);
  digitalWrite(M2_IN4, LOW);
  analogWrite(M2_ENB, 0);
}

// ============================================================
//  计算单电机参数: (duty, is_wind, 实际耗时秒)
//  delta_mm > 0 = 放线, delta_mm < 0 = 收线
//  target_time < 0 = 全速模式（始终使用 FULL_DUTY=200）
//  motor_id: 0=M1(左), 1=M2(右)，用于应用校准系数
//
//  速度模型: 收线/放线各有独立速度（WIND_SPEED_AT_FULL / UNWIND_SPEED_AT_FULL）
//  运行时长 = 绳长变化量 / 速度 → 每个电机独立计时停止
// ============================================================
static float compute_motor_params(float delta_mm, uint8_t &duty,
                                   bool &is_wind, float target_time,
                                   uint8_t motor_id) {
  if (fabsf(delta_mm) < MIN_MOVE_MM) {
    duty = 0;
    is_wind = false;
    return 0.0f;
  }

  float factor  = (motor_id == 0) ? M1_FACTOR : M2_FACTOR;
  float abs_m   = fabsf(delta_mm) / 1000.0f;  // 转换为米
  is_wind       = (delta_mm < 0.0f);          // 负 = 收线, 正 = 放线

  // ── 根据方向选用对应速度 ──
  float speed_at_full = is_wind ? WIND_SPEED_AT_FULL : UNWIND_SPEED_AT_FULL;

  if (target_time < 0.0f) {
    // ── 全速模式: duty=FULL_DUTY ──
    duty = FULL_DUTY;
    float v_max = speed_at_full * factor;
    return abs_m / v_max;
  }

  // ── 匹配目标时间：反算所需速度 → 占空比 ──
  float v_needed_real  = abs_m / target_time;
  float v_needed_model = v_needed_real / factor;

  // 模型可达到的速度范围
  float v_min = speed_at_full * ((float)MIN_DUTY / (float)FULL_DUTY);
  float v_max = speed_at_full;

  // 钳位
  if (v_needed_model < v_min) v_needed_model = v_min;
  if (v_needed_model > v_max) v_needed_model = v_max;

  // 由速度反算占空比: duty = (v / speed_at_full) * FULL_DUTY
  long d = lroundf((v_needed_model / speed_at_full) * (float)FULL_DUTY);
  duty = (uint8_t)constrain(d, (long)MIN_DUTY, (long)FULL_DUTY);

  float v_actual_model = speed_at_full * ((float)duty / (float)FULL_DUTY);
  float v_actual_real  = v_actual_model * factor;
  return abs_m / v_actual_real;  // 返回实际耗时
}

// ============================================================
//  moveto：移动到目标 XY（阻塞执行）
//  ★ 双电机独立全速运行，各自按绳长变化量计时停止
// ============================================================
void moveto(float target_X, float target_Y) {
  float target_L1, target_L2;
  IK(target_X, target_Y, target_L1, target_L2);

  float dL1 = target_L1 - current_L1_mm;
  float dL2 = target_L2 - current_L2_mm;

#if DEBUG_MOTOR
  Serial.print(F("[MOVE] X=")); Serial.print(target_X);
  Serial.print(F(" Y=")); Serial.print(target_Y);
  Serial.print(F(" | curL1=")); Serial.print(current_L1_mm, 1);
  Serial.print(F(" curL2=")); Serial.print(current_L2_mm, 1);
  Serial.print(F(" | tgtL1=")); Serial.print(target_L1, 1);
  Serial.print(F(" tgtL2=")); Serial.println(target_L2, 1);
#endif

  // 移动量太小，跳过
  if (fabsf(dL1) < MIN_MOVE_MM && fabsf(dL2) < MIN_MOVE_MM) {
    current_position[X_AXIS] = target_X;
    current_position[Y_AXIS] = target_Y;
    return;
  }

  uint8_t duty1, duty2;
  bool is_wind1, is_wind2;
  float time1_sec, time2_sec;

  // ── 独立全速：每个电机始终以 FULL_DUTY 运行，各自按时长停止 ──
  time1_sec = compute_motor_params(dL1, duty1, is_wind1, -1.0f, 0);
  time2_sec = compute_motor_params(dL2, duty2, is_wind2, -1.0f, 1);

#if DEBUG_MOTOR
  Serial.print(F("[MOTOR] M1: dL=")); Serial.print(dL1, 1);
  Serial.print(F("mm ")); Serial.print(is_wind1 ? "WIND" : "UNWIND");
  Serial.print(F(" D=")); Serial.print(duty1);
  Serial.print(F(" t=")); Serial.print(time1_sec, 3);
  Serial.print(F("s | M2: dL=")); Serial.print(dL2, 1);
  Serial.print(F("mm ")); Serial.print(is_wind2 ? "WIND" : "UNWIND");
  Serial.print(F(" D=")); Serial.print(duty2);
  Serial.print(F(" t=")); Serial.print(time2_sec, 3);
  Serial.println(F("s"));
#endif

  // ── 同时启动两个电机 ──
  set_motor_m1(is_wind1, duty1);
  set_motor_m2(is_wind2, duty2);

  // ── 各自按自己的时间停止 ──
  unsigned long t1_us = (unsigned long)(time1_sec * 1000000.0f);
  unsigned long t2_us = (unsigned long)(time2_sec * 1000000.0f);
  unsigned long start_us = micros();
  bool m1_done = false, m2_done = false;

  while (!m1_done || !m2_done) {
    unsigned long elapsed = micros() - start_us;
    if (!m1_done && elapsed >= t1_us) {
      stop_motor_m1();
      m1_done = true;
    }
    if (!m2_done && elapsed >= t2_us) {
      stop_motor_m2();
      m2_done = true;
    }
  }

  // L298N 快停刹车 50ms
  digitalWrite(M1_IN1, HIGH);
  digitalWrite(M1_IN2, HIGH);
  digitalWrite(M2_IN3, HIGH);
  digitalWrite(M2_IN4, HIGH);
  delay(50);
  digitalWrite(M1_IN1, LOW);
  digitalWrite(M1_IN2, LOW);
  digitalWrite(M2_IN3, LOW);
  digitalWrite(M2_IN4, LOW);

  current_L1_mm = target_L1;
  current_L2_mm = target_L2;
  current_position[X_AXIS] = target_X;
  current_position[Y_AXIS] = target_Y;
}

// ============================================================
//  直线移动
// ============================================================
void buffer_line_to_destination() {
  moveto(destination[X_AXIS], destination[Y_AXIS]);
}

// ============================================================
//  圆弧移动（分段直线逼近）
// ============================================================
void buffer_arc_to_destination(float (&offset)[2], bool clockwise) {
  const byte p_axis = X_AXIS, q_axis = Y_AXIS;

  float r_P = -offset[0], r_Q = -offset[1];
  const float radius   = HYPOT(r_P, r_Q);
  const float center_P = current_position[p_axis] - r_P;
  const float center_Q = current_position[q_axis] - r_Q;
  const float rt_X     = destination[p_axis] - center_P;
  const float rt_Y     = destination[q_axis] - center_Q;

  float angular_travel = ATAN2(r_P * rt_Y - r_Q * rt_X,
                                r_P * rt_X + r_Q * rt_Y);

  if (angular_travel < 0) angular_travel += RADIANS(360);
  if (clockwise)          angular_travel -= RADIANS(360);

  if (angular_travel == 0.0f &&
      current_position[p_axis] == destination[p_axis] &&
      current_position[q_axis] == destination[q_axis]) {
    angular_travel = RADIANS(360);
  }

  const float arc_len = fabsf(angular_travel * radius);
  if (arc_len < 0.001f) return;

  uint16_t segments = max(1, (int)(arc_len / MM_PER_ARC_SEGMENT));

  const float theta      = angular_travel / segments;
  const float sin_T      = theta;
  const float cos_T      = 1.0f - 0.5f * theta * theta;
  int8_t recalc_count    = N_ARC_CORRECTION;
  float raw[XY];

  for (uint16_t i = 1; i < segments; ++i) {
    if (--recalc_count) {
      float r_new_Q = r_P * sin_T + r_Q * cos_T;
      r_P = r_P * cos_T - r_Q * sin_T;
      r_Q = r_new_Q;
    } else {
      recalc_count = N_ARC_CORRECTION;
      float ang   = i * theta;
      float cos_i = cosf(ang), sin_i = sinf(ang);
      r_P = -offset[0] * cos_i + offset[1] * sin_i;
      r_Q = -offset[0] * sin_i - offset[1] * cos_i;
    }
    raw[p_axis] = center_P + r_P;
    raw[q_axis] = center_Q + r_Q;
    moveto(raw[p_axis], raw[q_axis]);
  }
  moveto(destination[p_axis], destination[q_axis]);
}
