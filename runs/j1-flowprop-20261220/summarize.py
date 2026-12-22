"""Table for this folder: python runs/j1-flowprop-20261220/summarize.py [--csv summary.csv]"""

import sys
from pathlib import Path

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root))
from tools.j1_freeze_summary import main  # noqa: E402

raise SystemExit(main([str(Path(__file__).parent), *sys.argv[1:]]))
