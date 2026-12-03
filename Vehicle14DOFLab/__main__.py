"""Launch the manual 14 DOF driving workbench."""

import argparse
from pathlib import Path


def main(argv=None):
    parser = argparse.ArgumentParser(description="LP03 14 DOF manual driving workbench")
    parser.add_argument("--config", type=Path, help="Vehicle configuration to load")
    parser.add_argument("--gui", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args(argv)

    from .gui import main as open_workbench

    open_workbench(args.config)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
