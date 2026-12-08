"""Verify the RAM images from the command line."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ti_motor._ram_images import check_pair, main, verify_image

__all__ = ["check_pair", "verify_image"]


if __name__ == "__main__":
    main()
