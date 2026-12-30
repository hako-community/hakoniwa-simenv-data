"""道路の環境（形・路面の反射・雨）の試験。numpy だけで動く。  python -m unittest tests.test_road"""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src"), str(REPO / "src" / "city_pipeline")]

from hakoniwa_envsim.road import SURFACES, Rain, Spray, film_loss_db, Road, load_radar, load_road, load_weather, two_ray_power  # noqa: E402
from hakoniwa_envsim.road.rain import mie, water_permittivity  # noqa: E402

EX = REPO / "examples" / "road"


class Shape(unittest.TestCase):
    def test_circle(self):
        """半径 100 m の円を 1/4 進むと、(100, 100) で北を向く"""
        r = Road(dict(name="q", segments=[dict(length=50 * math.pi, curvature=.01)], lanes=[], pavements=[]))
        x, y, h = r.pose(r.length)
        self.assertAlmostEqual(x, 100, 6)
        self.assertAlmostEqual(y, 100, 6)
        self.assertAlmostEqual(h, math.pi / 2, 9)
        self.assertAlmostEqual(r.pose(r.length, 5)[0], 95, 6)              # 左 = 円の内側

    def test_round_trip(self):
        r = load_road(EX / "highway_curve.road.json")
        for s in np.linspace(1, r.length - 1, 40):
            for d in (-10.5, 0, 3.2):
                got = r.locate(*r.pose(s, d)[:2])
                self.assertAlmostEqual(got[0], s, 3)
                self.assertAlmostEqual(got[1], d, 3)

    def test_boxes_follow_road(self):
        """箱の一覧：舗装は端から端まで切れ目なく、ガードレールは決めた位置から 3 cm 以内"""
        r = load_road(EX / "highway_curve.road.json")
        boxes = r.to_obb()["results"]
        self.assertEqual(len(boxes), len({b["id"] for b in boxes}))
        for b in boxes:
            if b["id"].startswith("rail_0"):
                c, s = math.cos(b["yaw_rad"]), math.sin(b["yaw_rad"])
                for u in (-.95, 0, .95):
                    q = r.locate(b["center"][0] + u * b["half_size"][0] * c, b["center"][1] + u * b["half_size"][0] * s)
                    self.assertLess(abs(q[1] - 3.2), .03)
        slabs = [b for b in boxes if b["id"].startswith("pavement_0")]
        for s in np.linspace(.5, r.length - .5, 300):
            for d in (-6.0, 2.5):
                x, y, _h = r.pose(s, d)
                hit = [b for b in slabs if self._inside(b, x, y)]
                self.assertTrue(hit, (s, d))

    @staticmethod
    def _inside(b, x, y):
        dx, dy, c, s = x - b["center"][0], y - b["center"][1], math.cos(b["yaw_rad"]), math.sin(b["yaw_rad"])
        return abs(dx * c + dy * s) <= b["half_size"][0] + 1e-3 and abs(-dx * s + dy * c) <= b["half_size"][1] + .03

    def test_mirror(self):
        """まっすぐな道では鏡と同じ（鏡像までの距離）。反対側にいる相手には跳ねない。カーブでも入る角と出る角が等しい"""
        r = load_road(EX / "highway_straight.road.json")
        a, b = r.pose(100, 0)[:2], r.pose(140, -3.5)[:2]
        got = {round(m["y"], 1): m for m in r.mirror(a, b)}
        self.assertEqual(set(got), {3.2, -7.0})
        self.assertAlmostEqual(got[3.2]["length"], math.hypot(40, 9.9), 4)
        self.assertAlmostEqual(got[-7.0]["length"], math.hypot(40, 10.5), 4)
        self.assertEqual([round(m["y"], 1) for m in r.mirror(a, r.pose(140, -10.5)[:2])], [3.2])
        r = load_road(EX / "highway_curve.road.json")
        a, b = r.pose(200, 0)[:2], r.pose(260, -3.5)[:2]
        found = r.mirror(a, b)
        self.assertTrue(found)
        for m in found:
            s, _d = r.locate(m["x"], m["y"])
            t = r.pose(s)[2]
            u = [((q[0] - m["x"]) * math.cos(t) + (q[1] - m["y"]) * math.sin(t)) / math.dist(q, (m["x"], m["y"])) for q in (a, b)]
            self.assertAlmostEqual(u[0], -u[1], 3)

    def test_pair(self):
        """既存の build_pair で、MuJoCo と Godot の同じ箱になる"""
        import build_pair
        import conventions as conv
        with tempfile.TemporaryDirectory() as t:
            t = Path(t)
            (t / "r.json").write_text(json.dumps(load_road(EX / "highway_curve.road.json").to_obb()), encoding="utf-8")
            build_pair.build_pair(str(t / "r.json"), str(t / "e.xml"), str(t / "e.tscn"))
            a, b = conv.parse_mjcf_boxes(t / "e.xml"), conv.parse_tscn_boxes(t / "e.tscn")
        self.assertEqual(set(a), set(b))
        for k in a:
            p, q = conv.mjcf_box_corners_enu(a[k]["pos"], a[k]["size"], a[k]["yaw_deg"]), conv.godot_box_corners_enu(b[k])
            for u in p:                                                    # 角の並び順は丸めで入れ替わるので、一番近い角と比べる
                self.assertLess(min(math.dist(u, v) for v in q), 2e-3, k)

    def test_schema_fields(self):
        """見本の定義が、schema の必須の項目と名前を守る"""
        sc = json.loads((REPO / "src/hakoniwa_envsim/schemas/road.schema.json").read_text(encoding="utf-8"))
        self.assertEqual(set(sc["properties"]["surface"]["enum"]), set(SURFACES))
        for p in EX.glob("*.road.json"):
            d = json.loads(p.read_text(encoding="utf-8"))
            self.assertFalse(set(sc["required"]) - set(d))
            self.assertFalse(set(d) - set(sc["properties"]))


class Wave(unittest.TestCase):
    def test_normal_incidence(self):
        """真上から：|r| = (√ε−1)/(√ε+1)。横・縦で同じ"""
        s = SURFACES["concrete"]
        smooth = type(s)("x", s.permittivity, 0.0)
        want = (math.sqrt(4.46) - 1) / (math.sqrt(4.46) + 1)
        for pol in "vh":
            self.assertAlmostEqual(abs(smooth.reflection(math.pi / 2, pol=pol)), want, 9)

    def test_grazing_and_brewster(self):
        for s in SURFACES.values():
            for surf in (s, s.wet(.5)):
                self.assertAlmostEqual(complex(surf.reflection(1e-6)).real, -1, 3)
        flat = type(SURFACES["concrete"])("x", 4.0, 0.0)
        self.assertLess(abs(flat.reflection(math.atan(1 / 2), pol="v")), 1e-9)          # ブルースター角
        self.assertGreater(abs(flat.reflection(math.atan(1 / 2), pol="h")), .4)

    def test_thick_film_is_water(self):
        """水の膜が厚ければ、水だけの面と同じ"""
        eps = np.conj(water_permittivity(77e9, 15))
        water = type(SURFACES["concrete"])("w", eps, 0.0)
        self.assertAlmostEqual(abs(type(water)("a", 8.6, 0.0, 30.0).reflection(.5) - water.reflection(.5)), 0, 6)

    def test_two_ray(self):
        """倍率は 0〜16。遠くでは弱め合いだけが残り、0 に近づく"""
        g = two_ray_power(SURFACES["asphalt_concrete"], np.linspace(5, 200, 5000), .6, .6)
        self.assertGreater(g.max(), 10)
        self.assertLess(g.min(), .02)
        self.assertLessEqual(g.max(), 16)
        self.assertLess(float(two_ray_power(SURFACES["asphalt_concrete"], 5000, .6, .6)), .01)
        no = type(SURFACES["concrete"])("air", 1.0, 0.0)
        self.assertAlmostEqual(float(two_ray_power(no, 50, .6, .6)), 1, 9)


class Weather(unittest.TestCase):
    def test_mie_limits(self):
        """小さい球はレイリー散乱、大きい球の消散効率は 2 へ近づく"""
        m = np.sqrt(np.conj(water_permittivity(77e9, 15)))
        x = .02
        k = (m * m - 1) / (m * m + 2)
        self.assertAlmostEqual(mie(x, m)[1] / (4 * x ** 4 * abs(k) ** 2), 1, 2)
        self.assertAlmostEqual(mie(200.0, m)[0], 2 + 1.99 * 200 ** (-2 / 3), 1)       # 縁の回り込みの項を含めた近似
        self.assertLess(abs(mie(3000.0, m)[0] - 2), .02)
        self.assertAlmostEqual(mie(1.0, 1.5 + 1j)[0], 2.336321, 5)                    # Mie 散乱の公開の例題（x=1, m=1.5+1i）

    def test_attenuation(self):
        """雨粒から計算した減衰と、ITU の表が 3 割以内で合う"""
        self.assertAlmostEqual(Rain(1).attenuation_db_per_km(77e9, "v"), 1.1276, 6)
        for rate in (5, 15, 25, 60):
            for f in (35e9, 60e9, 77e9):
                r = Rain(rate)
                self.assertLess(abs(r.mie_attenuation_db_per_km(f) / r.attenuation_db_per_km(f) - 1), .3, (rate, f))
        self.assertEqual(Rain(0).two_way_loss(100), 1)
        with self.assertRaises(ValueError):
            Rain(5).attenuation_db_per_km(24e9)

    def test_reflectivity_grows(self):
        e = [Rain(r).reflectivity() for r in (0, 5, 15, 60)]
        self.assertEqual(e, sorted(e))
        self.assertEqual(e[0], 0)

    def test_film(self):
        """水の膜の減り方が、77 GHz の公開の値（0.10 mm で 7.22 dB、0.80 mm で 27.46 dB）と 1 dB 以内で合う"""
        self.assertAlmostEqual(film_loss_db(.10), 7.22, delta=1)
        self.assertAlmostEqual(film_loss_db(.80), 27.46, delta=1)
        self.assertEqual(film_loss_db(0), 0)
        self.assertLess(film_loss_db(.1, 35e9), film_loss_db(.1))

    def test_spray(self):
        """水しぶきは水の量に比例し、水の量がゼロなら何も起きない"""
        self.assertAlmostEqual(Spray(2).reflectivity() / Spray(1).reflectivity(), 2, 9)
        self.assertAlmostEqual(Spray(2).attenuation_db_per_m() / Spray(1).attenuation_db_per_m(), 2, 9)
        self.assertEqual(Spray(0).reflectivity(), 0)

    def test_presets(self):
        w = load_weather(EX / "weather.json")
        self.assertEqual(w["dry"]["rain"].rate_mm_h, 0)
        self.assertGreater(w["heavy_rain"]["rain"].rate_mm_h, w["rain"]["rain"].rate_mm_h)


class Sensor(unittest.TestCase):
    def test_radar(self):
        """距離の細かさ c/2B と、測れる速さの上限 λ/4T"""
        r = load_radar(REPO / "examples" / "sensors" / "mmwave_radar.json")
        self.assertAlmostEqual(r["short"]["range_resolution"], .49965, 4)
        self.assertAlmostEqual(r["short"]["speed_max"] * 3.6, 139.9, 1)
        self.assertAlmostEqual(r["long"]["speed_max"] * 3.6, 58.3, 1)


if __name__ == "__main__":
    unittest.main()
