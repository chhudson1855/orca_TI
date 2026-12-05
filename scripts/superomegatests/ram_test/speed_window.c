/* CPU1-only instrumentation for a supervised single-shot 3 Hz RAM pulse. */
#define BENCH_DURATION_MS 300U
#define BENCH_WINDOW_TICKS 20U
#define BENCH_CUTOFF_COUNTS 2949L
#define BENCH_NO_WINDOW 0xFFFFU

enum BenchState {
    BENCH_IDLE, BENCH_RUNNING, BENCH_TIMED_OUT, BENCH_REFUSED,
    BENCH_ESTIMATE_LIMIT, BENCH_MOTOR_FAULT, BENCH_REQUEST_CLEARED, BENCH_COUNT_LIMIT
};

typedef struct {
    uint32_t elapsedTicks, isrCount;
    float32_t rampedHz, estimatedHz, demandA, iqA;
    uint16_t encoderCount, peerCount, encoderFlags, peerFlags;
    uint16_t rejected, crcErrors, fault, motorState;
} BenchSample;

typedef char benchSampleSize[(sizeof(BenchSample) == 20U) ? 1 : -1];
volatile uint16_t benchCommand, benchState, benchSamples, benchBefore;
volatile int16_t benchDelta;
#pragma RETAIN(benchClockHz)
volatile uint32_t benchClockHz = DEVICE_SYSCLK_FREQ;
#pragma DATA_SECTION(benchTrace, "dmaBuf_data")
volatile BenchSample benchTrace[BENCH_DURATION_MS + 1U];

static uint16_t benchFlags(const volatile MOTOR_Vars_t *motor, const volatile MT6826S_Obj *encoder)
{
    return (motor->encFirstCycle ? 1U : 0U) |
           (encoder->spiFault ? 2U : 0U) |
           (encoder->feedbackLost ? 4U : 0U) |
           (motor->flagRunIdentAndOnLine ? 8U : 0U) |
           (motor->enableSpeedCtrl ? 16U : 0U);
}

static void benchSnapshot(BenchSample *sample, uint32_t origin)
{
    const volatile MT6826S_Obj *encoder = motorVars_M1.MT6826S_M1_Handle;
    const volatile MT6826S_Obj *peer = motorVars_M2.MT6826S_M1_Handle;
    uint16_t attempt;
    for (attempt = 0; attempt < 2; attempt++)
    {
        uint32_t peerIsr = motorVars_M2.ISRCount;
        sample->isrCount = motorVars_M1.ISRCount;
        sample->elapsedTicks = origin - CPUTimer_getTimerCount(CPUTIMER1_BASE);
        sample->rampedHz = motorVars_M1.speed_int_Hz;
        sample->estimatedHz = motorVars_M1.speed_Hz;
        sample->demandA = motorVars_M1.IsRef_A;
        sample->iqA = motorVars_M1.Idq_in_A.value[1];
        sample->encoderCount = (uint16_t)motorVars_M1.encNow;
        sample->peerCount = (uint16_t)motorVars_M2.encNow;
        sample->encoderFlags = benchFlags(&motorVars_M1, encoder);
        sample->peerFlags = benchFlags(&motorVars_M2, peer);
        sample->rejected = encoder->invalidFrames;
        sample->crcErrors = encoder->crcErrorCnt;
        sample->fault = motorVars_M1.faultMtrNow.all;
        sample->motorState = motorVars_M1.motorState;
        if (sample->isrCount == motorVars_M1.ISRCount && peerIsr == motorVars_M2.ISRCount)
        {
            return;
        }
    }
    sample->encoderFlags |= 32U; // Snapshot crossed an ISR even after retry.
}

static void benchTick(void)
{
    static uint32_t origin;
    static uint16_t previous, windowTicks, highSpeedTicks;
    if (benchState == BENCH_IDLE && benchCommand == 1U)
    {
        const volatile MT6826S_Obj *encoder = motorVars_M1.MT6826S_M1_Handle;
        benchCommand = 0U;
        benchBefore = BENCH_NO_WINDOW;
        if (!motorVars_M1.flagInitializeDone || motorVars_M1.flagRunIdentAndOnLine ||
            motorVars_M1.flagEnableRunAndIdentify || motorVars_M1.flagEnableRestart ||
            motorVars_M2.flagRunIdentAndOnLine || motorVars_M2.flagEnableRunAndIdentify ||
            motorVars_M1.faultMtrNow.all || motorVars_M1.faultMtrUse.all ||
            motorVars_M1.stopWaitTimeCnt || !(motorVars_M1.maxCurrent_A > 0.0f &&
            motorVars_M1.maxCurrent_A <= 0.301f) || !motorVars_M1.encFirstCycle ||
            encoder->spiFault || encoder->feedbackLost || encoder->invalidFrames)
        {
            benchState = BENCH_REFUSED;
            return;
        }
        CPUTimer_disableInterrupt(CPUTIMER1_BASE);
        CPUTimer_stopTimer(CPUTIMER1_BASE);
        CPUTimer_setPreScaler(CPUTIMER1_BASE, 0U);
        CPUTimer_setPeriod(CPUTIMER1_BASE, 0xFFFFFFFFUL);
        CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);
        CPUTimer_startTimer(CPUTIMER1_BASE);
        origin = CPUTimer_getTimerCount(CPUTIMER1_BASE);
        motorVars_M1.speedRef_Hz = 3.0f;
        motorVars_M1.flagEnableRunAndIdentify = true;
        benchState = BENCH_RUNNING;
    }
    if (benchState != BENCH_RUNNING)
    {
        return;
    }

    uint16_t index = benchSamples;
    BenchSample sample;
    benchSnapshot(&sample, origin);
    uint16_t stop = BENCH_RUNNING;

    // Keep the original guard phase: first endpoints 0 and 19, then 19 and 39.
    if (++windowTicks == BENCH_WINDOW_TICKS)
    {
        int32_t delta = (int32_t)sample.encoderCount - benchTrace[previous].encoderCount;
        if (delta > 16384L)
        {
            delta -= 32768L;
        }
        else if (delta < -16384L)
        {
            delta += 32768L;
        }
        if (delta > BENCH_CUTOFF_COUNTS || delta < -BENCH_CUTOFF_COUNTS)
        {
            benchBefore = previous;
            benchDelta = (int16_t)delta;
            stop = BENCH_COUNT_LIMIT;
        }
        previous = index;
        windowTicks = 0U;
    }

    highSpeedTicks = (sample.estimatedHz > 4.5f || sample.estimatedHz < -4.5f) ?
                     highSpeedTicks + 1U : 0U;
    if (stop == BENCH_RUNNING)
    {
        stop = highSpeedTicks >= 10U ? BENCH_ESTIMATE_LIMIT :
               sample.fault ? BENCH_MOTOR_FAULT :
               !motorVars_M1.flagEnableRunAndIdentify ? BENCH_REQUEST_CLEARED :
               sample.elapsedTicks >= (DEVICE_SYSCLK_FREQ / 1000UL) * BENCH_DURATION_MS ||
               index == BENCH_DURATION_MS ? BENCH_TIMED_OUT : BENCH_RUNNING;
    }
    if (stop != BENCH_RUNNING)
    {
        motorVars_M1.flagEnableRunAndIdentify = false;
    }
    benchTrace[index] = sample;
    benchSamples = index + 1U;
    benchState = stop;
}
