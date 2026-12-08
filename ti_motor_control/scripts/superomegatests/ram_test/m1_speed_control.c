/* Inserted before runMotor1Control by the M1 speed-control RAM builder. */
#include "m1_speed_feedback.h"

#define M1_SPEED_BAD_TARGET_FAULT M_RESERVE_13_BIT

static M1SpeedFeedback m1SpeedFeedback;
#pragma RETAIN(m1SpeedTrip)
volatile uint16_t m1SpeedTrip;

static bool updateM1SpeedFeedback(MOTOR_Vars_t *motor, const USER_Params *user)
{
    MT6826S_Handle encoder = motor->MT6826S_M1_Handle;
    M1SpeedResult result = m1UpdateSpeed(
        &m1SpeedFeedback, encoder->angleDataReg[0], motor->ISRCount,
        user->ctrlFreq_Hz, user->motor_numPolePairs,
        motor->flagRunIdentAndOnLine, motor->speedRef_Hz, motor->speed_int_Hz);
    if (result == M1_SPEED_OK)
    {
        return true;
    }

    m1SpeedTrip = result;
    motor->flagEnableRunAndIdentify = false;
    HAL_disablePWM(motor->halMtrHandle);
    stopMotorControl(motorHandle_M1);
    motor->stopWaitTimeCnt = motor->motorSetsHandle->stopWaitTimeSet;
    motor->motorState = MOTOR_FAULT_STOP;
    if (result == M1_SPEED_BAD_STEP)
    {
        encoder->feedbackLost = true;
        motor->faultMtrNow.all |= M_ENCODER_FEEDBACK_BIT;
    }
    else if (result == M1_SPEED_OVERSPEED)
    {
        motor->faultMtrNow.all |= M_MOTOR_OVER_SPEED_BIT;
    }
    else
    {
        motor->faultMtrNow.all |= M1_SPEED_BAD_TARGET_FAULT;
    }
    return false;
}
