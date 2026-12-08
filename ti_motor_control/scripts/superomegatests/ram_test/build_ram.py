"""Build the two motor images from the prepared local source archive, offline."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import zipfile

from check_images import verify_image
from motor_feedback import prepare_feedback, replace_once

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUTPUT = ROOT / "build/ti-ram"
SOURCE = ROOT / "build/ti-bringup/firmware-sources.zip"
SOURCE_HASH = "0a50a9bc37c1a74c4e9c61ec6f84478ab6f6cd7ed79a665af97adc0b77d52b76"


def prepare_cpu1(root):
    main = root / "sys_main.c"
    code = main.read_text()
    code = replace_once(code, "volatile SYSTEM_Vars_t systemVars;", """
// The debugger releases this gate only after verifying both RAM images.
volatile uint16_t ramDebugStage;
volatile SYSTEM_Vars_t systemVars;""")
    code = replace_once(code, "    Device_init();", """
    MemCfg_setGSRAMControllerSel(MEMCFG_SECT_GS3, MEMCFG_GSRAMCONTROLLER_CPU2);
    MemCfg_setGSRAMControllerSel(MEMCFG_SECT_GS4, MEMCFG_GSRAMCONTROLLER_CPU2);
    SysCtl_allocateDxRAM(SYSCTL_D4RAM, SYSCTL_CPUSEL_CPU2);
    SysCtl_allocateDxRAM(SYSCTL_D5RAM, SYSCTL_CPUSEL_CPU2);
    ramDebugStage = 1U;
    while (ramDebugStage != 2U) {}
    Device_init();""")
    code = replace_once(code, "    Device_bootCPU2(BOOT_MODE_CPU2);",
                        "    HWREGH(0x3A100) = 0; // Clear our previous boot's sync flag.\n"
                        "    Device_bootCPU2(BOOTMODE_BOOT_TO_M0RAM);\n    ramDebugStage = 3U;")
    code = replace_once(code, "    HWREGH(0x3A100) = 0;\n\n    while",
                        "    while")
    code = replace_once(code, "    SysCtl_allocateFlashBank(SYSCTL_FLASH_BANK4, SYSCTL_CPUSEL_CPU2);", "")
    main.write_text(code)
    board = root / "tida-010992_E1/syscfg/board.c"
    code = replace_once(board.read_text(), "SYSCTL_D4RAM, SYSCTL_CPUSEL_CPU1",
                        "SYSCTL_D4RAM, SYSCTL_CPUSEL_CPU2")
    code, count = re.subn(r"(?m)^\s*SysCtl_allocateFlashBank\([^;]+;", "", code)
    if count != 5:
        raise ValueError("Unexpected board flash bank setup")
    board.write_text(code)


def compile_core(core, compiler_root, output):
    root = output / "work" / core
    project = root / "tida-010992_E1"
    generated = project / "syscfg"
    dest = output / core
    dest.mkdir(parents=True, exist_ok=True)
    compiler = compiler_root / "bin/cl2000.exe"
    includes = [root, generated, compiler_root / "include"]
    for path in re.findall(r'--include_path="([^"]+)"', (project / "ccsIncludes.opt").read_text()):
        marker = "/firmware/" + core + "/"
        if marker in path:
            includes.append(root / path.split(marker, 1)[1])

    rules = (project / "subdir_rules.mk").read_text()
    defines = re.findall(r"--define=(\w+)", rules)
    defines.remove("_FLASH")
    flags = ["-v28", "-ml", "-mt", "--cla_support=cla2", "--float_support=fpu64",
             "--tmu_support=tmu1", "--vcu_support=vcrc", "-O2", "--opt_for_speed=3",
             "--fp_mode=relaxed", "--abi=eabi", "--symdebug:dwarf", "--gen_func_subsections=on"]
    flags.extend("--define=" + name for name in defines)
    flags.extend("--include_path=" + str(p) for p in dict.fromkeys(includes))
    inputs = re.findall(r'"\./([^"]+\.obj)"', (project / "ccsObjs.opt").read_text())
    sources = [root / Path(obj).with_suffix(".c") for obj in inputs if not obj.startswith("syscfg/")]
    sources.extend(sorted(generated.glob("*.c")))
    objects = []
    with (dest / "build.log").open("w") as log:
        for source in sources:
            if not source.exists():
                source = source.with_suffix(".asm")
            objdir = dest / "obj" / source.parent.relative_to(root)
            objdir.mkdir(parents=True, exist_ok=True)
            subprocess.run([compiler, *flags, "--compile_only", "--obj_directory=" + str(objdir), source],
                           cwd=dest, stdout=log, stderr=subprocess.STDOUT, check=True)
            objects.append(objdir / source.with_suffix(".obj").name)
        image = dest / (core + "-ram.out")
        subprocess.run([compiler, *flags, "-z", "--define=" + core.upper(),
                        "--rom_model", "--stack_size=0x100", "--entry_point=code_start",
                        "--warn_sections", "--diag_error=10247", "--map_file=" + str(image.with_suffix(".map")),
                        "-o", image, *objects, root / "src_device/driverlib.lib", HERE / "motor_ram.cmd",
                        "--search_path=" + str(compiler_root / "lib"), "-llibc.a"],
                       cwd=dest, stdout=log, stderr=subprocess.STDOUT, check=True)
    return verify_image(image, core)


COMPILER = Path("C:/ti/ccs2101/ccs/tools/compiler/ti-cgt-c2000_25.11.1.LTS")
MOVED_M2_OUTPUT = ROOT / "build/ti-ram-m2-moved"
M1_SPEED_OUTPUT = ROOT / "build/ti-ram-m1-speed"


def prepare_moved_m2(root):
    """Reuse the measured offset when the complete M1 assembly moves to M2."""
    drive = root / "src_control/motor1_drive.c"
    code = drive.read_text()
    if code.count("HAND_M2_ENC_INIT") != 2:
        raise ValueError("Unexpected M2 encoder-offset references")
    drive.write_text(code.replace("HAND_M2_ENC_INIT", "HAND_M1_ENC_INIT"))

    main = root / "sys_main.c"
    code = replace_once(main.read_text(), "motorVars_M2.speedRef_Hz = USER_MOTOR1_INITIAL_FREQ_Hz;",
                        "motorVars_M2.speedRef_Hz = 1.0f;")
    main.write_text(code)


def prepare_finger_jog(root):
    main = root / "sys_main.c"
    code = replace_once(main.read_text(), "HAL_DRV_Handle DrvHandle;",
                        "HAL_DRV_Handle DrvHandle;\n\n" + (HERE / "finger_jog.c").read_text())
    code = replace_once(code, "            runMotor1Control(motorHandle_M1);",
                        "            fingerTick();\n            runMotor1Control(motorHandle_M1);")
    main.write_text(code)


def prepare_m1_speed_control(root):
    """Use encoder-count speed feedback in the CPU1 M1 ISR only."""
    drive = root / "src_control/motor1_drive.c"
    code = drive.read_text()
    isr_start = "__interrupt void motor1CtrlISR(void)"
    first, m1 = code.split(isr_start, 1)
    m1, second = m1.split("__interrupt void motor2CtrlISR(void)", 1)
    m1 = replace_once(m1, """    obj->angleMT6826S_rad = MT6826S_getElecAngle(obj->MT6826S_M1_Handle);""", """
    if (!updateM1SpeedFeedback(obj, objUser))
    {
        goto acknowledgeInterrupt;
    }
    obj->angleMT6826S_rad = MT6826S_getElecAngle(obj->MT6826S_M1_Handle);""")
    m1 = replace_once(m1, "    obj->speed_Hz = obj->speedMT6826S_Hz;",
                      "    obj->speed_Hz = m1SpeedFeedback.speedHz;")
    (drive.parent / "m1_speed_feedback.h").write_text((HERE / "m1_speed_feedback.h").read_text())
    control_start = "void runMotor1Control(MOTOR_Handle handle)"
    first = replace_once(first, control_start,
                         (HERE / "m1_speed_control.c").read_text() + "\n" + control_start)
    first = replace_once(first, "    obj->faultMtrPrev.all |= obj->faultMtrNow.all;", """
    if (handle == motorHandle_M1 && obj->flagEnableRunAndIdentify &&
        !obj->flagRunIdentAndOnLine && !m1SpeedTargetValid(obj->speedRef_Hz))
    {
        m1SpeedTrip = M1_SPEED_BAD_TARGET;
        obj->flagEnableRunAndIdentify = false;
        obj->faultMtrNow.all |= M1_SPEED_BAD_TARGET_FAULT;
    }
    obj->faultMtrPrev.all |= obj->faultMtrNow.all;""")
    drive.write_text(first + isr_start + m1 + "__interrupt void motor2CtrlISR(void)" + second)

    main = root / "sys_main.c"
    code = replace_once(main.read_text(), "motorVars_M1.speedRef_Hz = USER_MOTOR1_INITIAL_FREQ_Hz;",
                        "motorVars_M1.speedRef_Hz = 1.0f;")
    code = replace_once(code, "    initMotor1CtrlParameters(motorHandle_M1);",
                        "    initMotor1CtrlParameters(motorHandle_M1);\n"
                        "    motorVars_M1.faultMtrMask.all |= M_MOTOR_OVER_SPEED_BIT | M_RESERVE_13_BIT;")
    main.write_text(code)


def build(output, compiler, *, cpu1_patch=None):
    output = output.resolve()
    if hashlib.sha256(SOURCE.read_bytes()).hexdigest() != SOURCE_HASH:
        raise ValueError("The motor source archive differs from the reviewed version")
    with zipfile.ZipFile(SOURCE) as archive:
        archive.extractall(output / "work")
    prepare_cpu1(output / "work/cpu1")
    for core in ("cpu1", "cpu2"):
        prepare_feedback(output / "work" / core, core)
    if cpu1_patch is not None:
        cpu1_patch(output / "work/cpu1")
    images = {core: compile_core(core, compiler.resolve(), output) for core in ("cpu1", "cpu2")}
    manifest = {"source_sha256": SOURCE_HASH, "images": images}
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return images


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", type=Path, default=COMPILER)
    parser.add_argument("--output", type=Path, help="RAM build directory")
    parser.add_argument("--m2-moved-from-m1", action="store_true",
                        help="Build the verified configuration for the original M1 assembly on M2")
    parser.add_argument("--finger-control", action="store_true",
                        help="Build the separate firmware for bounded finger jogs")
    parser.add_argument("--m1-speed-control", action="store_true",
                        help="Build the M1 count-based speed feedback bench profile")
    args = parser.parse_args()
    if args.m1_speed_control and (args.m2_moved_from_m1 or args.finger_control):
        parser.error("--m1-speed-control uses the standard M1 assembly and its own RAM profile")
    output = MOVED_M2_OUTPUT if args.m2_moved_from_m1 else OUTPUT
    if args.finger_control:
        output = ROOT / "build" / ("ti-fingers-m2-moved" if args.m2_moved_from_m1 else "ti-fingers")
    if args.m1_speed_control:
        output = M1_SPEED_OUTPUT

    def patch_cpu1(root):
        if args.m2_moved_from_m1:
            prepare_moved_m2(root)
        if args.finger_control:
            prepare_finger_jog(root)
        if args.m1_speed_control:
            prepare_m1_speed_control(root)

    images = build(args.output or output, args.compiler, cpu1_patch=patch_cpu1)
    print(json.dumps(images, indent=2))


if __name__ == "__main__":
    main()
