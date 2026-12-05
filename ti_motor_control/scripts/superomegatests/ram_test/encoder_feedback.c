/* Inserted before runMotor1Control in the archived motor1_drive.c. */
#if defined(MOTOR1_MT6826S)
#define MT6826S_MAX_INVALID_FRAMES 16U // 1 ms at the configured 16 kHz ISR rate

static bool readEncoderFeedback(MOTOR_Vars_t *obj, MT6826S_Handle peer,
                                uint32_t mux, uint16_t nextSelection)
{
    MT6826S_Handle encoder = obj->MT6826S_M1_Handle;
    if (encoder->spiFault)
    {
        return false;
    }

    MT6826S_Frame frame = MT6826S_run(encoder);
    CLB_setGPREG(mux, nextSelection);
    if (frame == MT6826S_FRAME_READY)
    {
        encoder->invalidFrames = 0U;
        // Resume normal updates after the foreground loop has stopped the drive.
        return !encoder->feedbackLost || !obj->flagRunIdentAndOnLine;
    }

    if (frame == MT6826S_FRAME_FIFO_ERROR && obj->flagInitializeDone)
    {
        // A late or extra word can be mistaken for the other motor's frame.
        // Latch both sides until reinitialization resets the bus and scheduler.
        encoder->spiFault = true;
        peer->spiFault = true;
    }
    if (encoder->invalidFrames < MT6826S_MAX_INVALID_FRAMES)
    {
        encoder->invalidFrames++;
    }
    if (obj->flagRunIdentAndOnLine &&
        encoder->invalidFrames >= MT6826S_MAX_INVALID_FRAMES)
    {
        encoder->feedbackLost = true;
    }
    return false;
}

static void checkEncoderFeedback(MOTOR_Vars_t *obj, bool clearFaults)
{
    MT6826S_Handle encoder = obj->MT6826S_M1_Handle;
    bool encoderReady = !encoder->spiFault && obj->encFirstCycle &&
                        encoder->invalidFrames == 0U;
    if (clearFaults && !obj->flagRunIdentAndOnLine && encoderReady)
    {
        encoder->feedbackLost = false;
    }
    if (encoder->spiFault || encoder->feedbackLost ||
        (obj->flagEnableRunAndIdentify && !obj->flagRunIdentAndOnLine && !encoderReady))
    {
        if (obj->flagRunIdentAndOnLine)
        {
            stopMotorControl(obj);
            obj->stopWaitTimeCnt = obj->motorSetsHandle->stopWaitTimeSet;
            obj->motorState = MOTOR_FAULT_STOP;
        }
        obj->flagEnableRunAndIdentify = false;
        obj->faultMtrNow.all |= M_ENCODER_FEEDBACK_BIT;
    }
}
#endif
