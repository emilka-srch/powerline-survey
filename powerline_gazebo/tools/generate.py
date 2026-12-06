#!/usr/bin/env python3
"""Entry point used by the shell scripts: python3 tools/generate.py [options]."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from powerline_sim.cli import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
