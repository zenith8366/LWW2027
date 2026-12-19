#ifndef DRIVE_H
#define DRIVE_H

#include <stdint.h>

/* Open-loop differential drive. Positive yaw is counterclockwise. */
void drive_set_velocity(int16_t vx_mm_s, int16_t yaw_cdeg_s);

#endif
