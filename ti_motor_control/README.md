# TIDA-010992 Windows motor control kit

Copy this entire folder to a Windows PC, extract it if it arrived as a ZIP,
and open `motor_control.bat`. The menu starts the TI debug server, uploads
the bundled RAM programs, verifies them, and opens the selected motor's control prompt.
Firmware executes from RAM for this procedure. Logic-power loss discards the
session, so repeat Boot RAM after a power cycle.

The December 1, 2026 bench test confirmed both-core startup, live M1 readings,
setting writes, visible motor movement and a stop command. The test later lost
JTAG communication. Read the recovery section before operating the board.

## Equipment and software

- A TIDA-010992 E1 board with F28P650DK9 and an XDS110 connected in two-pin
  cJTAG mode. The launcher prepares OSCAN1 configuration.
- The Leadshine motor setup used by the source profile
  `LEADSHINE_FINGER_MTR_1`. M1's default current limit is 0.3 A. The retained
  `HAND_ID=4` encoder constants are intended for unloaded motors. Confirm these
  parameters against the actual motor before using this kit on another setup.
- The board's normal bench supply and a readily accessible supply stop.
  The tested bus voltage was approximately 24 V. Use the supply settings
  specified for the actual board and motor.
- Windows PowerShell 5.1 or later and Python 3.10 or later. Runtime scripts use
  Python's standard library.
- Code Composer Studio 12.8.1 with the C2000 device support and XDS110 drivers.
  The tested installation is `C:\ti\ccs1281\ccs`. CCS's debug session must
  release the probe. The CCS application window can stay closed.

The PC needs a CCS installation even when the application window is closed.
The launcher uses its DSS tooling and TI's installed TestServer library.
Compiled programs, symbols, maps and target configuration are included here.

## Configure this PC once

1. Place the complete `ti_motor_control` folder in a writable local directory.
   Extract the ZIP before launching. Keeping all files together also supports
   paths containing spaces.
2. Open `settings.json` in a text editor. Set `CcsRoot` to the CCS directory
   containing `ccs_base`. JSON paths use doubled backslashes.
3. Leave `PythonExe` empty to try `py -3`, then `python` when `py` is absent.
   To select a particular installation, set the full Python executable path.

   ```json
   {
     "CcsRoot": "C:\\ti\\ccs1281\\ccs",
     "PythonExe": "C:\\path\\to\\Python\\python.exe",
     "Port": 4444
   }
   ```

4. Open `motor_control.bat` and choose **1 — Check files and software**.
   It checks Python, CCS, both executable hashes and memory ranges, and prepares
   the runtime target configuration. Expected messages include
   `cpu1 RAM ranges and SHA-256 verified` and the equivalent for CPU2.
5. Read the runtime log path printed by the launcher. Each extracted folder
   gets a stable temporary directory based on its path. The workspace and
   live logs are stored there, outside this shareable folder.

The default ports are CPU1 on `127.0.0.1:4444` and CPU2 on `127.0.0.1:4445`.
Changing `Port` changes the base port, with CPU2 using the following port.
Use a single launcher window for a board.

## Boot both RAM programs

1. Keep motor motion disabled and all motor mechanisms clear. Connect the
   XDS110 to the board and PC. Release any CCS debug connection.
2. Apply board logic power using the normal board procedure. Laptop USB can
   power the probe while the target still needs its own supply. The supply-off
   recovery attempt on the tested setup could detect USB but could not access
   the target. If separate logic and drive supplies are available, keep drive
   power off through staging. A shared supply must power logic for JTAG access.
3. Choose **2 — Boot RAM and verify both cores**.
4. Allow up to two minutes for server startup. Debug operations have a 60-second
   timeout and the RAM client allows 70 seconds for a reply.
5. Wait for the successful staging message.

   ```text
   Both RAM images verified on target. Both cores halted before drive initialization.
   ```

The command writes checked RAM segments, verifies CPU1, and runs CPU1 to a
startup gate. CPU1 assigns RAM ownership to CPU2, allowing CPU2's image to be
uploaded and verified. Both cores finish halted before drive initialization.
The server remains available for the Operate action.

If staging fails, record the error and follow recovery. Proceed to Operate
after staging succeeds in the same logic-power session.

## Easy Controls for M1 or M2

### Python finger controls

Run `python finger_control.py` from this kit to stage the separate finger
firmware and open its prompt. Add `--moved-m2` when the original M1 motor
and encoder are connected to M2 with the same phase order. The attached motor
and encoder on each channel need the matching calibration. Close other motor
control sessions and keep the bench supply switch within reach.

For the first bench check, begin with both fingers clear of their stops.
Use `jog m1 +` and `jog m2 +` one at a time to identify which way each
motor turns, viewed from the same shaft end each time. Each jog ends at
150 ms or when either selected motor reaches 2,048 encoder counts of
relative travel. That count is a per-command limit. Absolute finger travel
and the fully open and closed positions need separate calibration.

Reopen the prompt with `--m1-close-sign` and `--m2-close-sign` set to `1`
if the positive jog is clockwise or `-1` if it is counterclockwise.
Then use `open m1`, `close m2`, `open both`, or `close both`.
`status` shows both encoders, faults and restart delays. `stop` clears
both run requests, and `quit` releases the probe. A jog can be refused
during the firmware restart delay.

To preview the direction commands without using the board, run:

```bat
python finger_control.py --dry-run --m1-close-sign 1 --m2-close-sign -1 open both
```

The signs in that example are illustrative. For an offline rebuild of the
finger images, use `build_ram.py --finger-control` and add
`--m2-moved-from-m1` for the moved-assembly profile.

### Numbered menu

Use **7 — Select motor** to choose M1 or M2. After **2 — Boot RAM** succeeds,
choose **6 — Easy Controls** for the selected channel when the powered setup
is ready. When changing speed, enter a value such as `5 ccw` or `5 cw` to set
the signed electrical speed in that direction. Initialization briefly enables PWM on all six channels for
current-offset calibration. The menu opens once both cores initialize.

Confirm the selected channel's encoder offset matches the connected motor
and encoder assembly. The bundled M1 and M2 offsets differ. If you move a
motor between the two channels, confirm the pairing before starting it.

### Use the motor and encoder moved from M1 to M2

Open `motor_control_m2_moved.bat` for the bench setup verified on December 4,
2026. This launcher selects M2 and loads the separate RAM images that apply
the tested assembly's encoder offset on M2. The target starts at 1 Hz after
each RAM boot, with a 0.3 A current limit. Use it when the original M1 motor
and encoder moved together with the same phase order.

Choose **2 — Boot RAM**, then **6 — Easy Controls for M2**. Verify the initial
target is **1 Hz** before pressing **1 — Start**. Use `motor_control.bat` for
the original axis calibrations and the standard M1/M2 selector.

### Oscillate M1 and M2 together

From the `ti_motor_control` directory, run:

```powershell
python oscillate_motor.py --motor both --stroke-s 0.7 --speed 5 --cycles 1
```

Use the standard RAM profile with its calibrated M1 and M2 assemblies. Add
`--m2-invert` for a mirrored M2 or `--dry-run` to verify the images and preview
the command without connecting. Both motors use timed strokes. The stroke timer
starts after both controllers report online. A fault or an offline controller
ends the run and requests a stop on both motors.

In `motor_control.bat`, choose **2 — Boot RAM**, then **8 — Oscillate M1 and M2**
for one cycle at 5 Hz with a 0.6-second stroke in each direction.

| Key | Action |
| --- | --- |
| `1` | Start the selected motor at the displayed speed target. |
| `2` | Request a stop and verify that the controller reports inactive. |
| `3` | Enter a speed in electrical Hz and see the target read back. Press Enter to keep the current target. |
| `4` | Show run state, target, ramped and measured speeds, current demand and limit, bus voltage and faults. |
| `Q` | Stop the selected motor, restore the session's original settings and return to the BAT menu. |

Each choice takes effect when you press Enter. Use the bench supply stop if
communication drops during motion.

After a stop, this firmware counts down about ten seconds before it can run
again. Easy Controls, the command prompt and the Python API reject Start
during the delay. Press Start again after the delay expires.

### Check speed tracking

Use **4** during a controlled run to compare target, ramped, measured and
filtered speed. An idle reading after **2** shows the stopped state. The ramped
value is the reference used by the speed controller. This Leadshine profile
sets the nominal minimum frequency to 5 Hz. With its configured one pole
pair, 5 electrical Hz corresponds to 300 shaft RPM if the motor tracks the
reference. Tracking at 1–3 Hz is unverified.

If the ramped value approaches the target but measured speed differs, check
current demand against its limit and record the faults. If measured speed jumps
or reverses unexpectedly, stop the run and save the readings for diagnosis.

Fault `0x1000` means encoder feedback was unavailable. The firmware holds
the last accepted readings across rejected frames. Repeated bad frames stop
the affected motor. A missing or misaligned SPI frame can invalidate both
motors on the shared bus and requires reinitializing the board before another
run. If the fault returns, inspect the encoder wiring and feedback before
starting again.

When `0x1000` appears, use **4** before exiting the session to capture the
encoder details. A **SPI framing fault** of 1 means the shared bus lost frame
alignment. **Feedback lost during run** of 1 means the controller rejected
feedback while active. The CRC error counter starts at zero at boot and wraps
after 65,535. Compare readings to see whether errors are accumulating.
Changing speed with **3** updates the current run. Use **1** to start from idle.

### M1 speed surge bench profile

The retained 2 Hz run log shows the requested speed was written and read back.
Replaying the archived angle observer with one synthetic 90° encoder step
produced an apparent 25 Hz reading on otherwise stationary input.
The M1 bench build feeds the speed loop with
signed encoder travel over 5 ms. The firmware rejects implausible single-frame
steps before they reach commutation, and stops M1 if the measured speed exceeds
the larger of the requested and ramped magnitudes by 1.5 Hz. This build accepts
signed targets up to 5 electrical Hz and starts with a 1 Hz target.

Build with the installed TI C2000 compiler, then open the M1 bench profile:

```powershell
python scripts/superomegatests/ram_test/build_ram.py --m1-speed-control --compiler C:/ti/ccs1281/ccs/tools/compiler/ti-cgt-c2000_22.6.1.LTS
.\motor_control.bat -M1SpeedControl
```

In the launcher, choose **2 — Boot RAM**, then **6 — Easy Controls**. Compare
**4 — Show live readings** at 1 Hz and 2 Hz with an independent shaft-speed
measurement. With one pole pair, the expected steady speeds are 60 and 120 RPM.
Fault `0x0800` indicates measured overspeed. Fault `0x1000` indicates a feedback
failure, including an implausible encoder step. Fault `0x2000` in this profile
indicates an out-of-range target. The older angle-observer reading remains
available in CCS as `motorVars_M1.speedMT6826S_Hz`.

The bench profile has passed offline tests. Shaft tracking above 1 Hz and the
cause of the reported physical surge still need an instrumented bench run.

## Initialize the drives and open the M1 prompt

1. Confirm the motor profile, encoder setup, supply and clearance. Apply drive
   power if it was held off during staging. Keep board logic power uninterrupted.
2. Choose **3 — Operate M1**. This releases the staging gate, configures the
   board, boots CPU2 and performs current-offset calibration. Startup briefly
   enables PWM on **all six channels**, even with M1's run request clear.
3. Wait for both cores to finish initialization. The command checks advancing
   interrupt counters on both cores, M1's run request, faults and current limit.
   Calibration can take tens of seconds. The initialization wait is 90 seconds.
4. The `ti-motor>` prompt appears after the checks pass. A successful idle line
   should show a bus voltage consistent with the supply, a current limit near
   0.3 A, a run request of 0 and faults of 0.

Use the prompt in this window to read and write M1. Keep this window open during
control. The motor session holds both debug connections.

## Motor functions at the prompt

Enter a function followed by its arguments, one command per line.

| Command | Action |
| --- | --- |
| `get_position` | Read motor shaft position in turns relative to the firmware's encoder reference. |
| `get_position degrees`, `get_position radians`, `get_position counts` | Select an output unit. Counts are the raw single-turn encoder reading and wrap each revolution. |
| `get_velocity` | Read the measured signed speed in electrical Hz. |
| `get_velocity_target` | Read the requested speed in electrical Hz. |
| `set_velocity 15.0` | Set the signed speed reference in electrical Hz. |
| `set_velocity 5 ccw`, `set_velocity 5 cw` | Set a speed magnitude and choose counterclockwise or clockwise firmware direction. `ccw` maps to the firmware's -1 sign; confirm physical direction for the connected wiring. |
| `set_direction ccw`, `set_direction cw` | Set the firmware direction field directly (`ccw` = -1, `cw` = +1). |
| `get_current`, `get_current_limit` | Read measured stator current or the configured current limit in amps. |
| `set_current_limit 0.3` | Set the current limit in amps. Use the matching motor profile. |
| `get_status` | Read initialization, run request, active state, faults, voltage and interrupt count. |
| `get_encoder_status` | Read the MT6826S framing and feedback flags, rejected-frame streak, and CRC count on the prepared RAM build. |
| `get VdcBus_V`, `set speedRef_Hz 15.0` | Read a named firmware field or write a supported setting. |
| `start`, `stop` | Set or clear the run request. Start checks initialization and faults. Stop checks that the controller reports inactive. |
| `oscillate [ROTATIONS] [CYCLES] [SPEED_HZ]` | Move back and forth by `ROTATIONS` turns (default `3.0`) for `CYCLES` round trips (default `1`; `0` until Ctrl+C) at `SPEED_HZ` (default `5.0`), reversing `speedRef_Hz` without triggering the restart delay. |
| `reset speedRef_Hz`, `reset` | Restore a setting or stop and restore the settings captured when the prompt opened. |

The position reading describes the motor shaft relative to the firmware's
encoder reference. The reference can change as M1 enters closed-loop control.
The Python API bench test found spurious multi-turn jumps during both brief
runs. Use the angle as diagnostic telemetry until the encoder wrap tracking
is verified.
Commanding or holding a position requires a position controller in the firmware.
`read FIELD` and `FIELD VALUE` remain available. Type `help` for the full
list of firmware fields.

## Read values before motion

Enter each line at `ti-motor>` and inspect its reply.

```text
read flagInitializeDone
read flagEnableRunAndIdentify
read flagRunIdentAndOnLine
read VdcBus_V
read faultMtrNow
read faultMtrUse
read maxCurrent_A
read ISRCount
read ISRCount
read speed_Hz
read encNow
```

Before a run, expect initialization 1, run request 0, controller active 0,
fault values 0 and a 0.3 A current limit. The interrupt count should advance.
Compare bus voltage with the physical supply. Investigate any inconsistent
reading before enabling the motor.

## Set a speed and briefly run M1

1. Save the original speed reference, then set and read back 15 Hz.

   ```text
   read speedRef_Hz
   speedRef_Hz 15.0
   read speedRef_Hz
   ```

2. Once the mechanism has clearance, issue the run command.

   ```text
   flagEnableRunAndIdentify 1
   ```

3. Observe M1 briefly. Read feedback and faults as needed, then issue the stop
   command promptly. Use the physical supply stop if motion is unexpected or
   the CLI loses communication.

   ```text
   read flagRunIdentAndOnLine
   read speed_Hz
   read encNow
   read Is_A
   read faultMtrNow
   flagEnableRunAndIdentify 0
   ```

4. Check the stop request, controller state, speed and faults. Allow speed to
   settle and confirm physically that motion has stopped.

   ```text
   read flagEnableRunAndIdentify
   read flagRunIdentAndOnLine
   read speed_Hz
   read faultMtrNow
   ```

The successful brief test reported approximately -4.40 Hz during startup with
a positive 15 Hz reference. Steady 15 Hz tracking and direction have yet to be
verified. Check direction against the mechanism before extending the run.

## Finish a session

1. Set `flagEnableRunAndIdentify 0` and confirm the stop as above.
2. Enter `exit` at `ti-motor>`. On a healthy connection the CLI requests a stop
   and restores the other writable settings captured when it opened.
3. The launcher stops its server after the control process ends and releases
   the probe. TI's TestServer halts a core when its client disconnects.
4. Switch off the motor supply. Keep motor wiring connected while removing
   power at the supply. USB can remain connected.
5. Choose **Q** to release any staged server and close the launcher. A new control session starts with
   **Boot RAM** again, including after a normal CLI exit.

Menu **4 — Stop the server** is also available after staging or a failed
startup. Finish motor control through the stop command and `exit` first.

## Recover from communication or startup errors

If communication fails during powered operation, switch off the motor supply
at its source. A failed connection can prevent both the stop write and settings
restoration. Use the physical stop when feedback is unavailable.

1. Save the error and the runtime logs before another Boot action replaces them.
   The menu prints the runtime directory after setup or an error.
2. Choose **4 — Stop the server** and release any CCS debug session.
3. Check probe wiring, ground, two-pin cJTAG selection and board power. Keep
   the motor clear. Power-cycle the board using its normal procedure.
4. Restore the logic power needed for JTAG, and repeat **Boot RAM**. Check both
   verification messages before choosing Operate again.
5. If target access still fails, collect the logs for review and leave motor
   supply power off.

| Message or symptom | Action |
| --- | --- |
| Python missing or too old | Set `PythonExe` in `settings.json` to Python 3.10+. |
| DSS launcher missing | Set `CcsRoot` to the CCS directory containing `ccs_base`. |
| Port already in use | Close the active control session, stop its server and keep one launcher window. Check other tools using 4444/4445. |
| Server startup timeout | Inspect `server.stdout.log`, `server.stderr.log` and `workspace/.metadata/.log` in the printed runtime directory. Stop the server before retrying. |
| RAM validation or image hash failure | Re-extract a clean copy of this kit or rebuild and validate the matching pair. |
| Expected an idle, halted core | Stop the current control session and start a fresh idle staging session. |
| Expected the staged CPU1 wait loop and CPU2 RAM entry | Stage both images again in the same logic-power session. |
| Initialization timeout or a fault value | Stop the session, switch off motor power and inspect the board, calibration and logs. |
| CPU1 stays uninitialized after warm restaging | A repeat test stalled in this state. Power-cycle the board and reconnect the probe before staging again. |
| JTAG `-1135` | The tested link failed with this error after a successful run and stop. Perform the recovery procedure. The cause remains unresolved. |
| IcePick `-2131` | Target registers could not be accessed. The tested supply-off attempt returned this error. Confirm target logic power and wiring before retrying. |

## Command-line use

Open Command Prompt in this folder. Each command returns an exit code.
The menu is available by running `motor_control.bat` without arguments.

```bat
motor_control.bat -Action check
motor_control.bat -Action boot
motor_control.bat -Action easy
motor_control.bat -Action operate
motor_control.bat -Action stop
```

Boot and Operate follow the same hardware conditions described above.
Easy opens the numbered controls. Operate opens the interactive `ti-motor>`
prompt. In menu mode, the launcher returns to its menu after the control
session ends.

To invoke a function directly, first complete **Boot RAM**. From this folder,
run Python with the staged image directory and a function with its parameters.
This claims the staged session, completes powered initialization, and releases
both connections on exit. Follow the Operate power and calibration steps above.

```bat
python -m ti_motor --ram-dir build/ti-ram get_position degrees
```

To open Easy Controls directly from Python's command line, use
`python -m ti_motor --ram-dir build/ti-ram --easy` after Boot RAM.

Use `--interactive` to keep the motor prompt open after a call. For example:

```bat
python -m ti_motor --ram-dir build/ti-ram --interactive set_velocity 15.0
```

Setting a velocity reference leaves the run request unchanged. Use `start` and
`stop` at the prompt when ready. If using a non-default port in `settings.json`,
pass the same base port with `--port`. Boot RAM again before opening a new
staged session.

For standalone back-and-forth oscillation (default 3.0 turns out and back),
run `python oscillate_motor.py` (or pass `--staged` after **Boot RAM**, or type
`oscillate` inside the `ti-motor>` prompt). See `osolate_instructions.txt` for
all options and safety notes.

## Import the Python library

Run Python from this folder, or include this folder on the importing project's
Python path. After **Boot RAM** succeeds, this example opens both cores,
completes powered initialization and reads telemetry. Use the same powered
calibration conditions as **Operate M1**.

```python
from ti_motor import open_ram_motor

with open_ram_motor(directory="build/ti-ram", port=4444) as motor:
    print(motor.get_status())
    print(motor.get_position("degrees"))
    print(motor.get_velocity())
    motor.set_current_limit(0.3)
    motor.set_velocity(15.0)
    print(motor.get_velocity_target())
```

Use `motor.start()` and `motor.stop()` inside the same session for motion.
The context attempts a stop if it issued a run request and then releases both
connections. Pass `restore_settings=True` to also capture and restore writable
settings, as the console does. TI's server halts the cores on disconnect. If
JTAG fails during motion, use the physical supply stop.

For an already initialized CPU1 session with a matching symbol file, use
`MotorController.connect(program, port=4444, resume=True)`. This path verifies
the image and resolves addresses. It assumes CPU2 is already initialized if the
firmware depends on it. Omit `resume` to leave the core's run state as found
while the connection is open.

## Files, sharing and review

Share this entire folder or its ZIP. The runtime folder in the Windows temporary
directory belongs to the current PC. A colleague needs their own CCS and Python
installations and should update `settings.json` for that PC.

| Location | Contents |
| --- | --- |
| `motor_control.bat` and `launch.ps1` | Windows entry point, menu and action handling. |
| `oscillate_motor.py` and `osolate_instructions.txt` | Standalone back-and-forth rotation script and usage instructions. |
| `settings.json` | Local CCS path, optional Python executable and base port. |
| `ti_motor` | Importable motor API, terminal entry point and RAM boot logic. |
| `scripts/superomegatests` | The tested DSS client, server and motor CLI. |
| `scripts/superomegatests/ram_test` | RAM uploader, validator, builder and linker layout. |
| `build/ti-ram` | Exact RAM executables, symbols, maps, hashes and build logs. |
| `build/ti-ram-m2-moved` | Verified RAM executables and hashes for the original M1 motor and encoder plugged into M2. |
| `build/ti-bringup/target-cjtag.ccxml` | F28P650DK9 XDS110 target configuration. |
| `build/ti-bringup/firmware-sources.zip` | Prepared source projects and generated configuration for review or rebuild. |
| `tests` | Offline tests for the motor API, CLI, DSS protocol and RAM staging. |

The package retains the source's notices and the project `LICENSE`.
Optional review commands, run from this folder, are:

```bat
python -m unittest discover -s tests -p "test_ti_*.py"
python scripts/superomegatests/ram_test/check_images.py
```

An optional rebuild needs the TI C2000 25.11.1.LTS compiler. The builder accepts
an alternate compiler directory through `--compiler` and reconstructs include
paths after extraction. Rebuilding replaces the generated RAM outputs in this
folder by default. Pass `--output` with a separate directory to keep a build
for comparison.

```bat
python scripts/superomegatests/ram_test/build_ram.py --compiler "C:\ti\ccs2101\ccs\tools\compiler\ti-cgt-c2000_25.11.1.LTS"
```

Rebuild the moved-assembly profile separately with:

```bat
python scripts/superomegatests/ram_test/build_ram.py --m2-moved-from-m1
```

## Bench record

The December 4 speed and encoder changes were rebuilt and checked offline.
The updated RAM images still need a bench test for sustained speed tracking
and encoder feedback on the connected hardware.

December 1, 2026 used the earlier RAM images with successful on-target
verification. All 43 CLI fields resolved from debug symbols. Both cores
completed calibration, initialization and interrupt checks. M1 reported 23.97 V,
a 0.3 A limit and zero faults. The reference changed from 5 to 15 Hz and read
back correctly. Encoder count changed from 2,927 to 17,798 during the brief run,
and the operator confirmed visible motion. After the stop command, run request
and active flag were 0, speed was about -0.059 Hz and the fault value was 0.

A later JTAG `-1135` error prevented final readings and settings restoration.
After supply power was switched off, a read-only recovery attempt failed with
`-2131`. Powered recovery and sustained speed/direction testing remain pending.
The standalone Windows wrapper is checked offline for relocation and setup.
The powered test above used the included underlying scripts.

A subsequent operator run on December 1 moved M1 for about half a second before
it stopped without an operator stop command. The first enable write succeeded.
The next write and the correctly spelled `read flagRunIdentAndOnLine` failed
with memory-access error `0x200000`. TI's server log recorded CPU2 JTAG error
`-1135` first. Cleanup's stop write also failed. The log establishes a lost
debug connection. The reason for the physical stop remains undetermined.
The operator then switched off motor supply power.

The updated CLI exits on the first failed target write, attempts its stop and
restore cleanup, and preserves the original error if cleanup also fails. It
prints an explicit supply-off instruction on cleanup failure. All 15 offline
tests pass, including the communication-error regressions. Debug-link stability
under powered motor operation still requires investigation.
