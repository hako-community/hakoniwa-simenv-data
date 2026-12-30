"""道路の定義から OBB JSON を作る。  python -m hakoniwa_envsim.road <x.road.json> <出力.obb.json>"""
import json
import sys
from pathlib import Path

from .alignment import load_road

if len(sys.argv) != 3:
    sys.exit(__doc__)
obb = load_road(sys.argv[1]).to_obb()
Path(sys.argv[2]).write_text(json.dumps(obb, ensure_ascii=False, indent=1), encoding="utf-8")
print(f"{sys.argv[2]}: {len(obb['results'])} 個の箱")
