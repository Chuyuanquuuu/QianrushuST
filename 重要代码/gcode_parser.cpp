#include "gcode_parser.h"
#include <Servo.h>

static Servo penServo;
static bool  servoAttached = false;


static void pen_up() {

}

static void pen_down() {

}

// ============================================================
//  主命令分发
// ============================================================
void process_parsed_command() {
  gcode_command.toUpperCase();

  if (gcode_command.indexOf('G') > -1) {
    int code = gcode_command.substring(
                 gcode_command.indexOf('G') + 1,
                 gcode_command.indexOf('G') + 3).toInt();
    switch (code) {
      case 0:
      case 1:  gcode_G0_G1();        break;
      case 2:  gcode_G2_G3(true);    break;
      case 3:  gcode_G2_G3(false);   break;
      case 4:  gcode_G4();           break;
      default: break;
    }
  } else if (gcode_command.indexOf('M') > -1) {
    int code = gcode_command.substring(
                 gcode_command.indexOf('M') + 1,
                 gcode_command.indexOf('M') + 3).toInt();
    switch (code) {
      case 3:  gcode_M3(); break;
      case 4:
      case 5:  gcode_M5(); break;
      default: break;
    }
  }
}

// ============================================================
//  G0 / G1：直线移动
// ============================================================
void gcode_G0_G1() {
  if (gcode_command.indexOf('X') > -1) {
    int xs = gcode_command.indexOf('X') + 1;
    int xe = gcode_command.length();
    if (gcode_command.indexOf('Y', xs) > -1) xe = gcode_command.indexOf('Y', xs);
    if (gcode_command.indexOf('Z', xs) > -1) xe = min(xe, (int)gcode_command.indexOf('Z', xs));
    if (gcode_command.indexOf('S', xs) > -1) xe = min(xe, (int)gcode_command.indexOf('S', xs));
    destination[X_AXIS] = gcode_command.substring(xs, xe).toFloat();
  }
  if (gcode_command.indexOf('Y') > -1) {
    int ys = gcode_command.indexOf('Y') + 1;
    int ye = gcode_command.length();
    if (gcode_command.indexOf('Z', ys) > -1) ye = gcode_command.indexOf('Z', ys);
    if (gcode_command.indexOf('S', ys) > -1) ye = min(ye, (int)gcode_command.indexOf('S', ys));
    destination[Y_AXIS] = gcode_command.substring(ys, ye).toFloat();
  }
  if (gcode_command.indexOf('Z') > -1) {
    int zs = gcode_command.indexOf('Z') + 1;
    int ze = gcode_command.length();
    if (gcode_command.indexOf('S', zs) > -1) ze = gcode_command.indexOf('S', zs);
    destination[Z_AXIS] = gcode_command.substring(zs, ze).toFloat();
    if (destination[Z_AXIS] > 0) pen_up();
    else                         pen_down();
  }
  buffer_line_to_destination();
}

// ============================================================
//  G2 / G3：圆弧移动
// ============================================================
void gcode_G2_G3(bool clockwise) {
  if (gcode_command.indexOf('X') > -1) {
    int xs = gcode_command.indexOf('X') + 1;
    int xe = gcode_command.length();
    if (gcode_command.indexOf('Y', xs) > -1) xe = gcode_command.indexOf('Y', xs);
    destination[X_AXIS] = gcode_command.substring(xs, xe).toFloat();
  }
  if (gcode_command.indexOf('Y') > -1) {
    int ys = gcode_command.indexOf('Y') + 1;
    int ye = gcode_command.length();
    if (gcode_command.indexOf('I', ys) > -1) ye = min(ye, (int)gcode_command.indexOf('I', ys));
    if (gcode_command.indexOf('J', ys) > -1) ye = min(ye, (int)gcode_command.indexOf('J', ys));
    if (gcode_command.indexOf('R', ys) > -1) ye = min(ye, (int)gcode_command.indexOf('R', ys));
    destination[Y_AXIS] = gcode_command.substring(ys, ye).toFloat();
  }

  float arc_offset[2] = {0.0f, 0.0f};

  if (gcode_command.indexOf('R') > -1) {
    float r  = gcode_command.substring(gcode_command.indexOf('R') + 1).toFloat();
    float p1 = current_position[X_AXIS], q1 = current_position[Y_AXIS];
    float p2 = destination[X_AXIS],      q2 = destination[Y_AXIS];
    if (r != 0.0f && (p2 != p1 || q2 != q1)) {
      float e  = (clockwise ^ (r < 0)) ? -1.0f : 1.0f;
      float dx = p2 - p1, dy = q2 - q1;
      float d  = sqrtf(dx*dx + dy*dy);
      float h  = sqrtf(r*r - (d*0.5f)*(d*0.5f));
      float mx = (p1+p2)*0.5f, my = (q1+q2)*0.5f;
      float sx = -dy/d, sy = dx/d;
      float cx = mx + e*h*sx, cy = my + e*h*sy;
      arc_offset[0] = cx - p1;
      arc_offset[1] = cy - q1;
    }
  } else {
    if (gcode_command.indexOf('I') > -1) {
      int is = gcode_command.indexOf('I') + 1;
      int ie = gcode_command.length();
      if (gcode_command.indexOf('J', is) > -1) ie = gcode_command.indexOf('J', is);
      arc_offset[0] = gcode_command.substring(is, ie).toFloat();
    }
    if (gcode_command.indexOf('J') > -1) {
      arc_offset[1] = gcode_command.substring(gcode_command.indexOf('J') + 1).toFloat();
    }
  }

  buffer_arc_to_destination(arc_offset, clockwise);
}

// ============================================================
//  G4：暂停（P=毫秒 / S=秒）
// ============================================================
void gcode_G4() {
  unsigned long ms = 0;
  if (gcode_command.indexOf('P') > -1)
    ms = (unsigned long)gcode_command.substring(gcode_command.indexOf('P') + 1).toFloat();
  else if (gcode_command.indexOf('S') > -1)
    ms = (unsigned long)(gcode_command.substring(gcode_command.indexOf('S') + 1).toFloat() * 1000);
  if (ms > 0) delay(ms);
}

// ============================================================
//  M3：落笔    M4/M5：抬笔
// ============================================================
void gcode_M3() { pen_down(); }
void gcode_M5() { pen_up();   }
