"""Run from a checkout, including before the scientific packages are installed."""

import sys
from pathlib import Path

# The setup menu needs only Python. Keep imports of plotting and SUMO tools
# inside the commands that use them.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from mixedflow.main import main

if __name__ == "__main__":
    sys.exit(main())
