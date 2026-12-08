#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "../scripts/superomegatests/ram_test/m1_speed_feedback.h"

#define ISR_HZ 16000.0f
#define WINDOW_TICKS 80U

static uint16_t encoderCount(float speedHz, uint32_t elapsed)
{
    int32_t traveled = (int32_t)roundf(speedHz * elapsed * M1_ENCODER_COUNTS_PER_TURN / ISR_HZ);
    return (uint16_t)((5L - traveled) & 32767L);
}

static void checkTracking(float targetHz)
{
    M1SpeedFeedback feedback = {0};
    // Seed just before the ISR counter rolls over. Skip two samples as if
    // CRC validation rejected them, and cross the encoder wrap at speed.
    uint32_t origin = UINT32_MAX - 35U;
    for (uint32_t index = 0; index <= 2U * WINDOW_TICKS; ++index)
    {
        if (index == 39U || index == 40U)
        {
            continue;
        }
        assert(m1UpdateSpeed(&feedback, encoderCount(targetHz, index), origin + index,
                             ISR_HZ, 1.0f, index != 0U, targetHz, targetHz) == M1_SPEED_OK);
    }
    assert(fabsf(feedback.speedHz - targetHz) < 0.01f);
}

static void checkOverspeed(float measuredHz, float targetHz)
{
    M1SpeedFeedback feedback = {0};
    for (uint32_t index = 0; index < WINDOW_TICKS; ++index)
    {
        assert(m1UpdateSpeed(&feedback, encoderCount(measuredHz, index), index,
                             ISR_HZ, 1.0f, index != 0U, targetHz, targetHz) == M1_SPEED_OK);
    }
    assert(m1UpdateSpeed(&feedback, encoderCount(measuredHz, WINDOW_TICKS), WINDOW_TICKS,
                         ISR_HZ, 1.0f, true, targetHz, targetHz) == M1_SPEED_OVERSPEED);
}

int main(void)
{
    checkTracking(0.0f);
    checkTracking(1.0f);
    checkTracking(2.0f);
    checkTracking(3.0f);
    checkTracking(5.0f);
    checkTracking(-2.0f);
    checkTracking(-5.0f);
    checkOverspeed(5.0f, 2.0f);
    checkOverspeed(-7.0f, -5.0f);

    M1SpeedFeedback feedback = {0};
    assert(m1UpdateSpeed(&feedback, 0U, 0U, ISR_HZ, 1.0f, false, 2.0f, 0.0f) == M1_SPEED_OK);
    // A 90-degree step would produce 25 Hz from the archived observer's
    // proportional term (100 rad/s per rad), even with zero shaft speed.
    assert(m1UpdateSpeed(&feedback, 8192U, 1U, ISR_HZ, 1.0f, true, 2.0f, 0.0f) == M1_SPEED_BAD_STEP);
    assert(feedback.previousCount == 0U);
    assert(feedback.speedHz == 0.0f);
    assert(m1UpdateSpeed(&feedback, 0U, 1U, ISR_HZ, 1.0f, true, 5.1f, 0.0f) == M1_SPEED_BAD_TARGET);
    assert(m1UpdateSpeed(&feedback, 0U, 81U, ISR_HZ, 1.0f, true, 2.0f, 0.0f) == M1_SPEED_BAD_STEP);
    assert(m1UpdateSpeed(&feedback, 8192U, 81U, ISR_HZ, 1.0f, false, 2.0f, 0.0f) == M1_SPEED_OK);
    assert(feedback.previousCount == 8192U);
    puts("M1 speed feedback tests passed");
    return 0;
}
