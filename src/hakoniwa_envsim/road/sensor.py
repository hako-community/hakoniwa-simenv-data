"""ミリ波レーダー（FMCW）の設定の見本を読み、測れる範囲と細かさを求める。"""
import json
from pathlib import Path

from .rain import C


def load_radar(path):
    """{設定の名前: 値の辞書}。range_* は距離 m、speed_* は視線方向の速さ m/s（speed_max は ± の片側、折り返しなしで測れる上限）"""
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    out = {}
    for name, mode in d["chirp_modes"].items():
        r = dict(d["common"], **mode, mount_height_m=d["mount_height_m"])
        if r["interval_s"] < r["sweep_s"]:
            raise ValueError(f"{name}: チャープの間隔が、掃く時間より短い")
        wave = C / (r["start_freq_hz"] + r["bandwidth_hz"] / 2)
        r["range_resolution"] = C / (2 * r["bandwidth_hz"])
        r["range_max"] = r["samples"] * r["range_resolution"]
        r["speed_max"] = wave / (4 * r["interval_s"])
        r["speed_resolution"] = wave / (2 * r["chirps"] * r["interval_s"])
        out[name] = r
    return out
