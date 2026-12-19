#include "drive.h"
#include "drive_config.h"
#include "motor.h"

#define PI_F 3.14159265359f

static float magnitude(float x) { return x < 0.0f ? -x : x; }

static int16_t wheel_permille(float speed_mm_s, float nominal_mm_s)
{
    float scaled = speed_mm_s * (1000.0f / nominal_mm_s);
    int16_t value = (int16_t)(scaled + (scaled < 0.0f ? -0.5f : 0.5f));
    /* Apply the same dead band in both directions. */
    if (value > -MOTOR_MIN_REVERSE_PERMILLE && value < MOTOR_MIN_REVERSE_PERMILLE) {
        return 0;
    }
    return value;
}

void drive_set_velocity(int16_t vx_mm_s, int16_t yaw_cdeg_s)
{
    const float nominal = PI_F * DRIVE_WHEEL_DIAMETER_MM * DRIVE_NOMINAL_RPM / 60.0f;
    const float half_delta = (float)yaw_cdeg_s * (PI_F / 18000.0f) * (DRIVE_TRACK_MM * 0.5f);
    float left = (float)vx_mm_s - half_delta;
    float right = (float)vx_mm_s + half_delta;
    const float peak = magnitude(left) > magnitude(right) ? magnitude(left) : magnitude(right);
    const float limit = nominal * (MOTOR_MAX_PERMILLE / 1000.0f);

    /* Scale both sides together to preserve the requested curvature. */
    if (peak > limit) {
        const float scale = limit / peak;
        left *= scale;
        right *= scale;
    }
    const int16_t l = wheel_permille(left, nominal);
    const int16_t r = wheel_permille(right, nominal);
    motor_set(WHEEL_FL, l);
    motor_set(WHEEL_FR, r);
    motor_set(WHEEL_RL, l);
    motor_set(WHEEL_RR, r);
}
