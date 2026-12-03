"""Compatibility entry point for the canonical firmware builder.

The nested firmware source tree is a historical snapshot. All new builds use
450expo/STM32G474RBT3_FW and the root build tool, including methods 10/11 and
--czt-points. The default output is 450expo/build; --output can override it.
"""

from pathlib import Path
import runpy


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[3]
    print(f"Using main firmware project: {root / 'STM32G474RBT3_FW'}", flush=True)
    runpy.run_path(str(root / "tools/build_firmware.py"), run_name="__main__")
