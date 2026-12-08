#ifndef ORCA_M1_SPEED_FEEDBACK_H
#define ORCA_M1_SPEED_FEEDBACK_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define M1_ENCODER_COUNTS_PER_TURN 32768L
#define M1_SPEED_MAX_TARGET_HZ 5.0f
#define M1_SPEED_OVERSHOOT_HZ 1.5f
#define M1_SPEED_STEP_LIMIT_HZ 20.0f
#define M1_SPEED_WINDOW_SECONDS 0.005f

typedef enum
{
    M1_SPEED_OK,
    M1_SPEED_BAD_STEP,
    M1_SPEED_OVERSPEED,
    M1_SPEED_BAD_TARGET
} M1SpeedResult;

typedef struct
{
    uint32_t previousTick, windowTick;
    int32_t windowDelta;
    uint16_t previousCount;
    bool initialized;
    float speedHz;
} M1SpeedFeedback;

static inline int32_t m1EncoderDelta(uint16_t current, uint16_t previous)
{
    int32_t delta = (int32_t)current - (int32_t)previous;
    if (delta > M1_ENCODER_COUNTS_PER_TURN / 2L)
    {
        delta -= M1_ENCODER_COUNTS_PER_TURN;
    }
    else if (delta < -M1_ENCODER_COUNTS_PER_TURN / 2L)
    {
        delta += M1_ENCODER_COUNTS_PER_TURN;
    }
    return delta;
}

static inline void m1ResetSpeed(M1SpeedFeedback *feedback, uint16_t count, uint32_t tick)
{
    feedback->previousTick = feedback->windowTick = tick;
    feedback->previousCount = count;
    feedback->windowDelta = 0;
    feedback->speedHz = 0.0f;
    feedback->initialized = true;
}

static inline bool m1SpeedTargetValid(float targetHz)
{
    return fabsf(targetHz) <= M1_SPEED_MAX_TARGET_HZ;
}

static inline M1SpeedResult m1UpdateSpeed(M1SpeedFeedback *feedback,
                                         uint16_t count, uint32_t tick,
                                         float tickHz, float polePairs,
                                         bool active, float targetHz,
                                         float rampedHz)
{
    if (active && !m1SpeedTargetValid(targetHz))
    {
        return M1_SPEED_BAD_TARGET;
    }

    uint32_t elapsed = tick - feedback->previousTick;
    uint32_t windowTicks = (uint32_t)(tickHz * M1_SPEED_WINDOW_SECONDS + 0.5f);
    if (!feedback->initialized)
    {
        m1ResetSpeed(feedback, count, tick);
        return M1_SPEED_OK;
    }

    int32_t delta = m1EncoderDelta(count, feedback->previousCount);
    float hzPerCount = tickHz * polePairs / (float)M1_ENCODER_COUNTS_PER_TURN;
    // Allow a few counts for encoder quantization and noise. The interval
    // includes skipped ISR samples, so a CRC reject cannot inflate speed.
    if (elapsed == 0U || elapsed > windowTicks ||
        (fabsf((float)delta) - 4.0f) * hzPerCount > M1_SPEED_STEP_LIMIT_HZ * (float)elapsed)
    {
        if (active)
        {
            return M1_SPEED_BAD_STEP;
        }
        m1ResetSpeed(feedback, count, tick);
        return M1_SPEED_OK;
    }
    feedback->previousTick = tick;
    feedback->previousCount = count;
    feedback->windowDelta += delta;

    uint32_t duration = tick - feedback->windowTick;
    if (duration >= windowTicks)
    {
        // The M1 profile uses a negative encoder angle convention.
        feedback->speedHz = -(float)feedback->windowDelta * hzPerCount / (float)duration;
        feedback->windowTick = tick;
        feedback->windowDelta = 0;
        float allowedHz = fmaxf(fabsf(targetHz), fabsf(rampedHz)) + M1_SPEED_OVERSHOOT_HZ;
        if (active && fabsf(feedback->speedHz) > allowedHz)
        {
            return M1_SPEED_OVERSPEED;
        }
    }
    return M1_SPEED_OK;
}

#endif
