/* CPU1, called by the existing 1 ms foreground control loop. */
#define FINGER_JOG_MS 150U
#define FINGER_TRAVEL_COUNTS 2048L
#define FINGER_STOP 16U

enum FingerState {
    FINGER_IDLE, FINGER_RUNNING, FINGER_TIMED_STOP, FINGER_REFUSED,
    FINGER_STOPPED, FINGER_INTERRUPTED, FINGER_TRAVEL_STOP
};

volatile uint16_t fingerCommand;
volatile uint16_t fingerState;

static bool fingerReady(volatile MOTOR_Vars_t *motor)
{
    const volatile MT6826S_Obj *encoder = motor->MT6826S_M1_Handle;
    return motor->flagInitializeDone && !motor->flagEnableRunAndIdentify &&
           !motor->flagRunIdentAndOnLine && !motor->flagEnableRestart &&
           !motor->flagEnableAlignment && !motor->flagEnableOffsetCalc &&
           !motor->faultMtrNow.all && !motor->faultMtrUse.all &&
           !motor->stopWaitTimeCnt && motor->maxCurrent_A > 0.0f &&
           motor->maxCurrent_A <= 0.30001f && motor->encFirstCycle &&
           !encoder->spiFault && !encoder->feedbackLost && !encoder->invalidFrames;
}

static void fingerStop(uint16_t state)
{
    motorVars_M1.flagEnableRunAndIdentify = false;
    motorVars_M2.flagEnableRunAndIdentify = false;
    fingerState = state;
}

static bool fingerTravelReached(int32_t count, int32_t start)
{
    int32_t delta = count - start;
    if (delta > 16384L)
    {
        delta -= 32768L;
    }
    else if (delta < -16384L)
    {
        delta += 32768L;
    }
    return delta >= FINGER_TRAVEL_COUNTS || delta <= -FINGER_TRAVEL_COUNTS;
}

static void fingerTick(void)
{
    static uint16_t active1, active2;
    static int32_t start1, start2;
    static uint32_t started;
    uint16_t command = fingerCommand;

    if (command == FINGER_STOP)
    {
        fingerStop(FINGER_STOPPED);
    }
    else if (fingerState == FINGER_RUNNING)
    {
        if (command || (active1 && (!motorVars_M1.flagEnableRunAndIdentify || motorVars_M1.faultMtrNow.all)) ||
            (active2 && (!motorVars_M2.flagEnableRunAndIdentify || motorVars_M2.faultMtrNow.all)) ||
            (!active1 && (motorVars_M1.flagEnableRunAndIdentify || motorVars_M1.flagRunIdentAndOnLine)) ||
            (!active2 && (motorVars_M2.flagEnableRunAndIdentify || motorVars_M2.flagRunIdentAndOnLine)))
        {
            fingerStop(FINGER_INTERRUPTED);
        }
        else if ((active1 && fingerTravelReached(motorVars_M1.encNow, start1)) ||
                 (active2 && fingerTravelReached(motorVars_M2.encNow, start2)))
        {
            fingerStop(FINGER_TRAVEL_STOP);
        }
        else if (started - CPUTimer_getTimerCount(CPUTIMER1_BASE) >=
                 DEVICE_SYSCLK_FREQ / 1000UL * FINGER_JOG_MS)
        {
            fingerStop(FINGER_TIMED_STOP);
        }
    }
    else if (command)
    {
        uint16_t axis1 = command & 3U;
        uint16_t axis2 = (command >> 2U) & 3U;
        if (command > 15U || axis1 == 3U || axis2 == 3U ||
            (axis1 && !fingerReady(&motorVars_M1)) ||
            (axis2 && !fingerReady(&motorVars_M2)) ||
            motorVars_M1.flagRunIdentAndOnLine || motorVars_M1.flagEnableRunAndIdentify ||
            motorVars_M2.flagRunIdentAndOnLine || motorVars_M2.flagEnableRunAndIdentify)
        {
            fingerStop(FINGER_REFUSED);
        }
        else
        {
            CPUTimer_stopTimer(CPUTIMER1_BASE);
            CPUTimer_disableInterrupt(CPUTIMER1_BASE);
            CPUTimer_setPreScaler(CPUTIMER1_BASE, 0U);
            CPUTimer_setPeriod(CPUTIMER1_BASE, 0xFFFFFFFFUL);
            CPUTimer_reloadTimerCounter(CPUTIMER1_BASE);
            CPUTimer_startTimer(CPUTIMER1_BASE);
            started = CPUTimer_getTimerCount(CPUTIMER1_BASE);
            active1 = axis1;
            active2 = axis2;
            if (axis1)
            {
                start1 = motorVars_M1.encNow;
                motorVars_M1.speedRef_Hz = axis1 == 1U ? 0.5f : -0.5f;
                motorVars_M1.flagEnableRunAndIdentify = true;
            }
            if (axis2)
            {
                start2 = motorVars_M2.encNow;
                motorVars_M2.speedRef_Hz = axis2 == 1U ? 0.5f : -0.5f;
                motorVars_M2.flagEnableRunAndIdentify = true;
            }
            fingerState = FINGER_RUNNING;
        }
    }
    else
    {
        // This RAM profile accepts run requests through its bounded jog only.
        motorVars_M1.flagEnableRunAndIdentify = false;
        motorVars_M2.flagEnableRunAndIdentify = false;
    }

    if (command)
    {
        fingerCommand = 0U;
    }
}
