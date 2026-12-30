"""道路の形。中心線（直線・円・緩和曲線）に沿った座標 (s, d) と、ENU（x=East, y=North, z=Up）を行き来する。

s = 中心線に沿った距離（m）、d = 中心線から左への距離（m）。路面の高さは z = 0（勾配・片勾配は扱わない）。
定義は road.schema.json。1 つの定義から、位置の計算と、箱の一覧（OBB JSON）の両方を作る。
"""
from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, List

import numpy as np

STEP = 0.25            # 中心線を積分する細かさ（m）
SAG = 0.02             # 曲線を短い箱で近似するときの、弧とのずれの上限（m）


class Road:
    def __init__(self, spec: Dict[str, Any]):
        self.spec = spec
        s, k = [0.0], []
        for seg in spec["segments"]:
            n = max(1, math.ceil(seg["length"] / STEP))
            k0 = seg.get("curvature", seg.get("curvature_start", 0.0))
            k1 = seg.get("curvature", seg.get("curvature_end", 0.0))
            mid = (np.arange(n) + .5) / n
            k += list(k0 + (k1 - k0) * mid)
            s += list(s[-1] + seg["length"] * (np.arange(n) + 1) / n)
        self.s, self._k = np.array(s), np.array(k)
        ds = np.diff(self.s)
        o = spec.get("origin", {})
        self._h = math.radians(o.get("heading_deg", 0.0)) + np.concatenate([[0.0], np.cumsum(self._k * ds)])
        mid = (self._h[1:] + self._h[:-1]) / 2
        chord = ds * np.sinc(self._k * ds / 2 / np.pi)                 # 円弧の弦の長さ
        self._x = o.get("x", 0.0) + np.concatenate([[0.0], np.cumsum(chord * np.cos(mid))])
        self._y = o.get("y", 0.0) + np.concatenate([[0.0], np.cumsum(chord * np.sin(mid))])
        self.length = float(self.s[-1])
        self.lanes = {ln["id"]: ln for ln in spec["lanes"]}

    def _cell(self, s):
        if not -1e-9 <= s <= self.length + 1e-9:
            raise ValueError(f"s = {s} は道路の外（0〜{self.length}）")
        i = min(max(int(np.searchsorted(self.s, s, "right")) - 1, 0), len(self._k) - 1)
        return i, s - self.s[i]

    def curvature(self, s: float) -> float:
        """1/m。左へ曲がるとき正"""
        return float(self._k[self._cell(s)[0]])

    def pose(self, s: float, d: float = 0.0):
        """(x, y, 道の向き rad)"""
        i, u = self._cell(s)
        k = self._k[i]
        h = self._h[i] + k * u
        a = self._h[i] + k * u / 2
        c = u * np.sinc(k * u / 2 / np.pi)
        return float(self._x[i] + c * math.cos(a) - d * math.sin(h)), float(self._y[i] + c * math.sin(a) + d * math.cos(h)), float(h)

    def locate(self, x: float, y: float):
        """(x, y) に一番近い (s, d)。道路の両端より外は、端に寄せる"""
        i = int(np.argmin((self._x - x) ** 2 + (self._y - y) ** 2))
        s = float(self.s[i])
        for _ in range(5):
            px, py, h = self.pose(s)
            e = (x - px) * math.cos(h) + (y - py) * math.sin(h)
            d = -(x - px) * math.sin(h) + (y - py) * math.cos(h)
            s = min(max(s + e / max(1 - self.curvature(s) * d, .1), 0.0), self.length)
        px, py, h = self.pose(s)
        return s, -(x - px) * math.sin(h) + (y - py) * math.cos(h)

    def mirror(self, a, b):
        """a から b へ、ガードレールで 1 回跳ねて届く道 [{x, y, length, loss_db, z_min, z_max}]。a, b = (x, y)

        (x, y) = 跳ねる点、length = 道のり（m）。鏡のように、道のりが極値になる点（フェルマーの原理）を探す。
        ガードレールの同じ側にいる 2 点だけ。ほかの物にさえぎられるかは調べない。
        """
        out = []
        (sa, da), (sb, db) = self.locate(*a), self.locate(*b)
        for r in self.spec.get("roadside", []):
            if r["kind"] != "guardrail" or "mmwave_loss_db" not in r or (da - r["d"]) * (db - r["d"]) <= 0:
                continue
            i, j = np.searchsorted(self.s, [min(sa, sb), max(sa, sb)])
            if j - i < 3:
                continue
            x, y = self._x[i:j + 1] - r["d"] * np.sin(self._h[i:j + 1]), self._y[i:j + 1] + r["d"] * np.cos(self._h[i:j + 1])
            path = np.hypot(x - a[0], y - a[1]) + np.hypot(x - b[0], y - b[1])
            step = np.diff(path)
            for n in np.nonzero(step[:-1] * step[1:] <= 0)[0]:
                curve = step[n + 1] - step[n]
                u = .5 - step[n + 1] / curve if curve else 0.0             # 3 点の放物線の頂点（真ん中の点から、刻みいくつ分か）
                s = float(np.interp(i + n + 1 + u, np.arange(len(self.s)), self.s))
                px, py, _h = self.pose(s, r["d"])
                out.append(dict(x=px, y=py, length=math.dist(a, (px, py)) + math.dist((px, py), b), loss_db=r["mmwave_loss_db"], z_min=r["z_min"], z_max=r["z_max"]))
        return out

    def posts(self) -> List[Dict[str, Any]]:
        """道ばたの柱の一覧 [{id, s, d, x, y, z, rcs_m2}]。z は反射する所の高さ"""
        out = []
        for j, r in enumerate(self.spec.get("roadside", [])):
            if r["kind"] == "posts":
                for n, s in enumerate(np.arange(r.get("start", 0.0), self.length, r["spacing"])):
                    x, y, h = self.pose(float(s), r["d"])
                    out.append(dict(id=f"post_{j}_{n}", s=float(s), d=r["d"], x=x, y=y, heading=h, z=r["height"], width=r.get("width", .1), rcs_m2=r.get("rcs_m2", 0.0)))
        return out

    def _cuts(self, a, b):
        """区間 [a, b] を、弧とのずれが SAG 以内の短い区間に切る"""
        s = a
        while s < b - 1e-6:
            k = max(abs(self.curvature(min(s + u, b))) for u in (0.0, 5.0, 10.0))
            e = min(b, s + min(50.0, math.sqrt(8 * SAG / k) if k > 1e-6 else 50.0))
            if k <= 1e-6:                                              # 直線の途中で曲がり始める所をまたがない
                inside = np.nonzero(np.abs(self._k[(self.s[:-1] >= s) & (self.s[:-1] < e)]) > 1e-6)[0]
                if len(inside):
                    e = max(s + 5.0, float(self.s[np.searchsorted(self.s, s) + inside[0]]))
                    e = min(e, b)
            yield s, e
            s = e

    def _strip(self, name, a, b, d, width, z0, z1, rgba):
        out = []
        for n, (p, q) in enumerate(self._cuts(a, b)):
            x0, y0, h0 = self.pose(p, d)
            x1, y1, h1 = self.pose(q, d)
            extra = width / 2 * abs(math.tan((h1 - h0) / 2))           # 曲がりの外側にすき間を作らない
            out.append(dict(id=f"{name}_{n}", center=[(x0 + x1) / 2, (y0 + y1) / 2], half_size=[math.hypot(x1 - x0, y1 - y0) / 2 + extra, width / 2],
                            yaw_rad=math.atan2(y1 - y0, x1 - x0), zmin=z0, zmax=z1, rgba=rgba))
        return out

    def to_obb(self) -> Dict[str, Any]:
        """箱の一覧（OBB JSON、ENU）。路面の上の面が z = 0。src/city_pipeline/build_pair.py で env.xml と env.tscn にできる"""
        sp, out = self.spec, []
        for i, p in enumerate(sp["pavements"]):
            out += self._strip(f"pavement_{i}", 0.0, self.length, (p["d_min"] + p["d_max"]) / 2, p["d_max"] - p["d_min"], -.1, 0.0, [.29, .31, .33, 1.0])
        for i, m in enumerate(sp.get("markings", [])):
            if m["type"] == "solid":
                out += self._strip(f"line_{i}", 0.0, self.length, m["d"], m.get("width", .15), 0.0, .005, [.9, .9, .88, 1.0])
            else:
                for n, s in enumerate(np.arange(0.0, self.length - m["dash"], m["dash"] + m["gap"])):
                    out += self._strip(f"dash_{i}_{n}", float(s), float(s) + m["dash"], m["d"], m.get("width", .15), 0.0, .005, [.9, .9, .88, 1.0])
        for i, r in enumerate(sp.get("roadside", [])):
            if r["kind"] == "guardrail":
                out += self._strip(f"rail_{i}", 0.0, self.length, r["d"], .08, r["z_min"], r["z_max"], [.79, .81, .83, 1.0])
        for p in self.posts():
            w = p["width"] / 2
            out.append(dict(id=p["id"], center=[p["x"], p["y"]], half_size=[w, w], yaw_rad=p["heading"], zmin=0.0, zmax=p["z"], rgba=[.6, .63, .66, 1.0]))
        for b in out:
            b["center"] = [round(v, 5) for v in b["center"]]
            b["half_size"] = [round(v, 5) for v in b["half_size"]]
            b["yaw_rad"] = round(b["yaw_rad"], 7)
        return dict(_comment=f"road '{sp['name']}' から作った箱の一覧（手で直さない）", coordinate_system="enu", results=out)


def load_road(path) -> Road:
    return Road(json.loads(Path(path).read_text(encoding="utf-8")))
