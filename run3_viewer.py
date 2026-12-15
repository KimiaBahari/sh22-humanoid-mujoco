"""Backward-compatible shim: `python run3_viewer.py walk --speed 0.4` == `python run3.py walk --speed 0.4 --viewer`."""
import sys
from run3 import main

if __name__ == "__main__":
    args = sys.argv[1:]
    if "--viewer" not in args:
        args.append("--viewer")
    main(args)
