from contextlib import contextmanager
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ti_motor._ram_images import OUT, check_pair
from ti_motor.controller import MotorController
from ti_motor.ram import open_ram_motor


@contextmanager
def connect_ram_session(directory=OUT, port=4444, restore_settings=True):
    """Connects whether the cores are freshly staged (stage 1) or already running (stage 3)."""
    try:
        with open_ram_motor(directory=directory, port=port, restore_settings=restore_settings) as motor:
            yield motor
    except RuntimeError as err:
        if "Expected the staged CPU1 wait loop" not in str(err):
            raise
        images = check_pair(directory)
        with MotorController.connect(
            images["cpu1"][0], port=port, resume=True, restore_settings=restore_settings
        ) as motor:
            yield motor


def move_back_and_forth(
    rotations: float = 2.0,
    speed_hz: float = 15.0,
    cycles: int = 3,
    directory=OUT,
    port: int = 4444,
):
    """
    Moves the motor forward +rotations, then backward -rotations,
    repeating for the specified number of full back-and-forth cycles.
    """
    with connect_ram_session(directory=directory, port=port, restore_settings=True) as motor:
        start_pos = motor.get_position("turns")
        print(f"Starting position: {start_pos:.3f} turns")

        try:
            for cycle in range(1, cycles + 1):
                # 1. Move Forward (+X rotations from start_pos)
                forward_target = start_pos + rotations
                motor.set_velocity(abs(speed_hz))
                motor.start()
                print(f"[Cycle {cycle}/{cycles}] Moving forward to {forward_target:.3f} turns...")

                while motor.get_position("turns") < forward_target:
                    time.sleep(0.01)

                # 2. Move Backward (-X rotations from start_pos)
                reverse_target = start_pos - rotations
                motor.set_velocity(-abs(speed_hz))
                print(f"[Cycle {cycle}/{cycles}] Moving backward to {reverse_target:.3f} turns...")

                while motor.get_position("turns") > reverse_target:
                    time.sleep(0.01)

        finally:
            # Always command 0 speed and stop the motor on completion or Ctrl+C
            motor.set_velocity(0.0)
            motor.stop()
            end_pos = motor.get_position("turns")
            print(f"Stopped at {end_pos:.3f} turns (net delta: {end_pos - start_pos:.3f} turns)")


if __name__ == "__main__":
    move_back_and_forth(
        rotations=2.0,
        speed_hz=15.0,
        cycles=3,
    )