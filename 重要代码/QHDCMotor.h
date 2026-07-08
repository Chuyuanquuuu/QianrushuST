#ifndef QH_DC_MOTOR_H
#define QH_DC_MOTOR_H

#include "QH_Configuration.h"

void dc_motor_init();
void IK(float x, float y, float &L1_mm, float &L2_mm);
void moveto(float x, float y);
void buffer_line_to_destination();
void buffer_arc_to_destination(float (&offset)[2], bool clockwise);

#endif
