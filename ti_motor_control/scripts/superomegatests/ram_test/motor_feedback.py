"""Apply the feedback fixes to the verified, extracted TI RAM build sources."""

from pathlib import Path
import re

HERE = Path(__file__).resolve().parent


def replace_once(text, old, new):
    if text.count(old) != 1:
        raise ValueError(f"Source differs from expected version at {old!r}")
    return text.replace(old, new)


def prepare_feedback(root, core):
    encoder = root / "libraries/observers/MT6826S_pos_sensor"
    header = encoder / "MT6826S.h"
    code = replace_once(header.read_text(), "void calc_crc(uint16_t *data, uint16_t *crc);",
                        "void calc_crc(uint16_t *data, uint32_t *crc);")
    code = replace_once(code, "    float32_t polePairs;", """    volatile uint16_t invalidFrames;
    volatile bool spiFault;
    volatile bool feedbackLost;

    float32_t polePairs;""")
    start = code.index("\nstatic inline void MT6826S_run(")
    end = code.index("\n} // end of MT6826S_calcAngle() functions", start) + len(
        "\n} // end of MT6826S_calcAngle() functions")
    code = code[:start] + """
typedef enum
{
    MT6826S_FRAME_READY,
    MT6826S_FRAME_INVALID,
    MT6826S_FRAME_FIFO_ERROR
} MT6826S_Frame;

MT6826S_Frame MT6826S_run(MT6826S_Handle obj);
""" + code[end:]
    header.write_text(code)
    source = encoder / "MT6826S.c"
    source.write_text(source.read_text() + "\n" + (HERE / "mt6826s_receive.c").read_text())

    common = root / "src_control/motor_common.h"
    code = replace_once(common.read_text(), "#define M_MASK_ALL_FAULT_BITS",
                        "#define M_ENCODER_FEEDBACK_BIT      0x1000\n\n#define M_MASK_ALL_FAULT_BITS")
    common.write_text(code)

    if core == "cpu1":
        pairs = ((1, 2, "CLB_SPI_BASE"),)
    else:
        pairs = ((3, 4, "CLB_SPIB_BASE"), (5, 6, "CLB_SPIC_BASE"))
        main = root / "sys_main.c"
        main.write_text(replace_once(main.read_text(), "    Device_init();",
                                     "    HWREGH(0x3B100) = 0; // Clear our previous boot's sync flag.\n"
                                     "    Device_init();"))

    drive = root / "src_control/motor1_drive.c"
    code = prepare_drive(drive.read_text(), pairs)
    drive.write_text(code)


def prepare_drive(code, pairs):
    control = "void runMotor1Control(MOTOR_Handle handle)"
    code = replace_once(code, control, (HERE / "encoder_feedback.c").read_text() + "\n" + control)
    code = replace_once(code, """    obj->faultMtrPrev.all |= obj->faultMtrNow.all;
    obj->faultMtrUse.all = obj->faultMtrNow.all & obj->faultMtrMask.all;

""", "")
    code = replace_once(code, "    if(obj->flagClearFaults == true)",
                        "    bool clearFaults = obj->flagClearFaults;\n    if(clearFaults)")
    code = replace_once(code, """        obj->flagClearFaults = false;
    }

    if(obj->flagEnableRunAndIdentify == true)""", """        obj->flagClearFaults = false;
    }

#if defined(MOTOR1_MT6826S)
    checkEncoderFeedback(obj, clearFaults);
#endif

    obj->faultMtrPrev.all |= obj->faultMtrNow.all;
    obj->faultMtrUse.all = obj->faultMtrNow.all & (obj->faultMtrMask.all | M_ENCODER_FEEDBACK_BIT);

    // Discard an early manual request instead of starting later on its own.
    if(!obj->flagRunIdentAndOnLine && obj->stopWaitTimeCnt != 0U &&
       !obj->flagEnableRestart)
    {
        obj->flagEnableRunAndIdentify = false;
    }

    if(obj->flagEnableRunAndIdentify == true)""")
    code = replace_once(code, """        #if defined(MOTOR1_ENC) || defined(MOTOR1_TFORMAT_ENC) || defined(MOTOR1_MT6826S)
            if(obj->motorState >= MOTOR_CL_RUNNING)""", """        #if defined(MOTOR1_MT6826S)
            TRAJ_setTargetValue(obj->trajHandle_spd, obj->speedRef_Hz);
        #elif defined(MOTOR1_ENC) || defined(MOTOR1_TFORMAT_ENC)
            if(obj->motorState >= MOTOR_CL_RUNNING)""")

    # Install the same offline commutation offset before the first feedback sample.
    axes = [axis for first, second, _ in pairs for axis in (first, second)]
    for axis in axes:
        init = f"    obj->MT6826S_M1_Handle = MT6826S_init(&MT6826S_M{axis}, sizeof(MT6826S_M{axis}));"
        start = code.index(init)
        end = code.index("USER_MOTOR1_NUM_POLE_PAIRS);", start) + len("USER_MOTOR1_NUM_POLE_PAIRS);")
        code = code[:end] + f"""
#if (DMC_BUILDLEVEL == DMC_LEVEL_4) && !defined(HAND_ALIGN) && !MT6826S_CAL_ENABLE
    obj->MT6826S_M1_Handle->initThetaElec_PU = HAND_M{axis}_ENC_INIT * MT6826S_MECH_SCALAR;
#endif
""" + code[end:]

    align = """        rampFunc(&obj->Idq_out_A.value[0], obj->alignCurrent_A,
                 USER_MOTOR1_ALIGN_CURRENT_STEP_A);"""
    if code.count(align) != len(axes):
        raise ValueError("Unexpected number of MT6826S alignment paths")
    code = code.replace(align, """        if(obj->flagEnableAlignment)
        {
            rampFunc(&obj->Idq_out_A.value[0], obj->alignCurrent_A,
                     USER_MOTOR1_ALIGN_CURRENT_STEP_A);
        }""")

    for first, second, mux in pairs:
        for axis, peer, select in ((first, second, 2), (second, first, 0)):
            start = code.index(f"__interrupt void motor{axis}CtrlISR(void)\n{{")
            end = code.index("\n} // end of motor", start)
            isr = code[start:end]
            isr = replace_once(isr, "    MT6826S_run(obj->MT6826S_M1_Handle);", f"""    if(!readEncoderFeedback(obj, motorVars_M{peer}.MT6826S_M1_Handle, {mux}, {select}U))
    {{
        goto acknowledgeInterrupt;
    }}""")
            isr, removed = re.subn(rf"(?m)^    CLB_setGPREG\({mux},\s*{select}\);\n\n", "", isr)
            if removed != 1:
                raise ValueError(f"Unexpected encoder mux selection in M{axis} ISR")
            ack = isr.rindex("#if defined(SDFM_I_SENSE)")
            guard = "#if defined(MOTOR1_MT6826S)\n" if axis in (1, 3) else ""
            label = guard + "acknowledgeInterrupt:\n" + ("#endif\n" if guard else "")
            code = code[:start] + isr[:ack] + label + isr[ack:] + code[end:]

    return code
