"""Frozen desktop launcher; the SDK remains the implementation entry point."""
from __future__ import annotations

import multiprocessing
import sys
import traceback
from pathlib import Path


def launch() -> None:
    multiprocessing.freeze_support()
    log = None
    if getattr(sys, "frozen", False) and sys.stdout is None:
        directory = Path.home() / ".rone" / "logs"
        directory.mkdir(parents=True, exist_ok=True)
        log = (directory / "workbench.log").open("a", encoding="utf-8", buffering=1)
        sys.stdout = sys.stderr = log
    try:
        from rone_swerve.workbench import main
        main()
    except Exception:
        traceback.print_exc()
        raise
    finally:
        if log:
            log.flush()


if __name__ == "__main__":
    launch()
