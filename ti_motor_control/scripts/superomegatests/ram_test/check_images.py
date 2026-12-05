"""Verify the RAM images from the command line."""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))

from ti_motor._ram_images import OUT, check_pair, verify_image

__all__ = ["check_pair", "verify_image"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path, default=OUT)
    check_pair(parser.parse_args().directory)
