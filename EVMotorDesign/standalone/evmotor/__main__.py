"""Entry point for `python -m evmotor` and for the frozen executable.

The import is absolute rather than relative: when PyInstaller freezes this
module as the entry script it runs without package context, so a relative
import would fail.
"""
from evmotor.cli import main

if __name__ == "__main__":
    raise SystemExit(main())
