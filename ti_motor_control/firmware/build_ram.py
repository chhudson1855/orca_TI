"""Build the two motor images from the prepared local source archive, offline."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import stat
import subprocess
import sys
import zipfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from motor_feedback import prepare_feedback, replace_once
from ti_motor._ram_images import verify_image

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
MJ_OUTPUT = ROOT / "build/ti-ram-mj"
MJ_M1_ENC_INIT = 16.0
MJ_M2_ENC_INIT = 62.0


def _format_enc_literal(value):
    numeric = float(value)
    if not math.isfinite(numeric) or numeric < 0.0 or numeric >= 32768.0:
        raise ValueError(f"Encoder init offset must be in [0, 32768), got {value!r}")
    text = f"{numeric:g}"
    if "." not in text and "e" not in text.lower():
        text = f"{text}.0"
    return f"({text}f)"


def _replace_cal_define(section, macro, literal):
    pattern = rf"(#define\s+{macro}\s+)\([^)]+\)"
    updated, count = re.subn(pattern, rf"\g<1>{literal}", section)
    if count != 1:
        raise ValueError(f"Expected one {macro} definition in HAND_ID == 4 block, found {count}")
    return updated


def prepare_encoder_inits(root, *, m1_enc_init=None, m2_enc_init=None):
    """Patch HAND_M1_ENC_INIT / HAND_M2_ENC_INIT under HAND_ID == 4 in hand_motor_cal.h."""
    if m1_enc_init is None and m2_enc_init is None:
        return
    header = root / "src_motor/hand_motor_cal.h"
    code = header.read_text()
    if "#define HAND_ID     4" not in code:
        raise ValueError("Expected HAND_ID == 4 to be active in hand_motor_cal.h")
    marker = "#elif (HAND_ID == 4)"
    start = code.index(marker)
    end = code.index("#endif", start)
    section = code[start:end]
    if m1_enc_init is not None:
        section = _replace_cal_define(section, "HAND_M1_ENC_INIT", _format_enc_literal(m1_enc_init))
    if m2_enc_init is not None:
        section = _replace_cal_define(section, "HAND_M2_ENC_INIT", _format_enc_literal(m2_enc_init))
    header.write_text(code[:start] + section + code[end:])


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


def prepare_spi_margin(root):
    """Slow shared MT6826S SPI to 5 MHz and tolerate 3 ms (48-frame) CRC bursts."""
    board_h = root / "tida-010992_E1/syscfg/board.h"
    board_h.write_text(replace_once(
        board_h.read_text(),
        "#define MT6826S_M1_SPI_BITRATE 12500000",
        "#define MT6826S_M1_SPI_BITRATE 5000000",
    ))
    mt_c = root / "libraries/observers/MT6826S_pos_sensor/MT6826S.c"
    mt_c.write_text(replace_once(
        mt_c.read_text(),
        "const uint32_t timeoutTicks = DEVICE_SYSCLK_FREQ / 125000UL; // 8 us",
        "const uint32_t timeoutTicks = DEVICE_SYSCLK_FREQ / 55000UL; // ~18 us at 5 MHz",
    ))
    drive = root / "src_control/motor1_drive.c"
    drive.write_text(replace_once(
        drive.read_text(),
        "#define MT6826S_MAX_INVALID_FRAMES 16U // 1 ms at the configured 16 kHz ISR rate",
        "#define MT6826S_MAX_INVALID_FRAMES 48U // 3 ms at the configured 16 kHz ISR rate",
    ))


def _rmtree_writable(path):
    def on_err(func, target, _exc):
        os.chmod(target, stat.S_IWRITE)
        func(target)

    if path.exists():
        shutil.rmtree(path, onerror=on_err)


def build(output, compiler, *, cpu1_patch=None, clean=False):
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
    if clean:
        _rmtree_writable(output / "work")
        for core in ("cpu1", "cpu2"):
            _rmtree_writable(output / core / "obj")
    return images


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", type=Path, default=COMPILER)
    parser.add_argument("--output", type=Path, help="RAM build directory")
    parser.add_argument("--m2-moved-from-m1", action="store_true",
                        help="Build the verified configuration for the original M1 assembly on M2")
    parser.add_argument("--mj", action="store_true",
                        help="Build the MJ bench profile (M1=16.0, M2=62.0) into build/ti-ram-mj")
    parser.add_argument("--m1-enc-init", type=float,
                        help="Override HAND_M1_ENC_INIT encoder alignment count (0..32767.x)")
    parser.add_argument("--m2-enc-init", type=float,
                        help="Override HAND_M2_ENC_INIT encoder alignment count (0..32767.x)")
    parser.add_argument("--finger-control", action="store_true",
                        help="Build the separate firmware for bounded finger jogs")
    parser.add_argument("--clean", action="store_true",
                        help="Remove temporary extracted work/ and obj/ directories after compiling")
    args = parser.parse_args()
    if args.mj and args.m2_moved_from_m1:
        parser.error("--mj and --m2-moved-from-m1 cannot be used together")
    m1_enc_init = MJ_M1_ENC_INIT if args.mj and args.m1_enc_init is None else args.m1_enc_init
    m2_enc_init = MJ_M2_ENC_INIT if args.mj and args.m2_enc_init is None else args.m2_enc_init

    if args.finger_control:
        if args.m2_moved_from_m1:
            suffix = "ti-fingers-m2-moved"
        elif args.mj:
            suffix = "ti-fingers-mj"
        else:
            suffix = "ti-fingers"
        output = ROOT / "build" / suffix
    elif args.m2_moved_from_m1:
        output = MOVED_M2_OUTPUT
    elif args.mj:
        output = MJ_OUTPUT
    else:
        output = OUTPUT

    def patch_cpu1(root):
        if m1_enc_init is not None or m2_enc_init is not None:
            prepare_encoder_inits(root, m1_enc_init=m1_enc_init, m2_enc_init=m2_enc_init)
        if args.mj:
            prepare_spi_margin(root)
        if args.m2_moved_from_m1:
            prepare_moved_m2(root)
        if args.finger_control:
            prepare_finger_jog(root)

    images = build(args.output or output, args.compiler, cpu1_patch=patch_cpu1, clean=args.clean)
    print(json.dumps(images, indent=2))


if __name__ == "__main__":
    main()
