"""Python controls for the TIDA-010992 motor controller through TI DSS."""

__all__ = ["MotorController", "open_ram_motor"]


def __getattr__(name):
    if name == "MotorController":
        from .controller import MotorController

        return MotorController
    if name == "open_ram_motor":
        from .ram import open_ram_motor

        return open_ram_motor
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
