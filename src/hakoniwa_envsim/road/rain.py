"""雨のミリ波への影響：減衰と、雨粒からの跳ね返り。

- 減衰：ITU-R P.838-3 の表（γ = k R^α、70〜80 GHz、縦・横の偏波、水平の道）
- 跳ね返り：雨粒の大きさの分布（Marshall–Palmer、N0 = 8000 /mm/m³、Λ = 4.1 R^-0.21 /mm）× 球の Mie 散乱。
  この分布はそのままだと指定より 1〜2 割強い雨になるので、落下速度と合わせて R mm/h ちょうどになるよう個数を直す
- 水の誘電率：二重デバイ模型（ITU-R P.840 の式）
雨粒は球とし、多重散乱・ひょう・雪・水しぶき・センサ表面の水滴は扱わない。
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

C = 299_792_458.0
#             GHz: (kH, αH, kV, αV)   ITU-R P.838-3 Table 5
P838 = {70: (1.0315, .7345, 1.0253, .7215), 71: (1.0468, .7318, 1.0409, .7193), 72: (1.0618, .7293, 1.0561, .7171), 73: (1.0764, .7268, 1.0711, .7150),
        74: (1.0908, .7244, 1.0857, .7130), 75: (1.1048, .7221, 1.1000, .7110), 76: (1.1185, .7199, 1.1139, .7091), 77: (1.1320, .7177, 1.1276, .7073),
        78: (1.1451, .7156, 1.1410, .7055), 79: (1.1579, .7135, 1.1541, .7038), 80: (1.1704, .7115, 1.1668, .7021)}


def water_permittivity(freq_hz, temperature_c=15.0) -> complex:
    """真水の比誘電率 ε' − jε''"""
    th, f = 300 / (temperature_c + 273.15), freq_hz / 1e9
    e0 = 77.66 + 103.3 * (th - 1)
    e1, e2 = .0671 * e0, 3.52
    fp = 20.20 - 146 * (th - 1) + 316 * (th - 1) ** 2
    fs = 39.8 * fp
    return e2 + (e0 - e1) / (1 + 1j * f / fp) + (e1 - e2) / (1 + 1j * f / fs)


def mie(x: float, m: complex):
    """球の Mie 散乱（Bohren & Huffman の式）。x = 2πa/λ、m = 屈折率 n + iκ。返すのは (消散効率, 後方散乱効率 σb/πa²)"""
    n = int(x + 4 * x ** (1 / 3) + 2)
    mx = m * x
    top = max(n, int(abs(mx))) + 15
    d = np.zeros(top + 1, complex)
    for i in range(top, 0, -1):
        d[i - 1] = i / mx - 1 / (d[i] + i / mx)
    p0, p1, c0, c1 = np.cos(x), np.sin(x), -np.sin(x), np.cos(x)
    ext, back = 0.0, 0j
    for i in range(1, n + 1):
        p, c = (2 * i - 1) / x * p1 - p0, (2 * i - 1) / x * c1 - c0
        xi, xi1 = p - 1j * c, p1 - 1j * c1
        u, v = d[i] / m + i / x, d[i] * m + i / x
        a, b = (u * p - p1) / (u * xi - xi1), (v * p - p1) / (v * xi - xi1)
        ext += (2 * i + 1) * (a + b).real
        back += (2 * i + 1) * (-1) ** i * (a - b)
        p0, p1, c0, c1 = p1, p, c1, c
    return 2 / x ** 2 * ext, abs(back) ** 2 / x ** 2


def _fall(dia):
    """雨粒の落ちる速さ（m/s）。Atlas ほか (1973) の式"""
    return np.maximum(9.65 - 10.3 * np.exp(-.6 * dia), 0)


@lru_cache(maxsize=64)
def _drops(freq_hz, temperature_c):
    dia = np.arange(.05, 7.0, .05)                                    # mm
    m = np.sqrt(np.conj(water_permittivity(freq_hz, temperature_c)))
    q = np.array([mie(np.pi * d * 1e-3 * freq_hz / C, m) for d in dia])
    area = np.pi * (dia * 1e-3 / 2) ** 2
    return dia, q[:, 0] * area, q[:, 1] * area


@dataclass(frozen=True)
class Rain:
    rate_mm_h: float = 0.0
    wind_east_mps: float = 0.0
    wind_north_mps: float = 0.0
    temperature_c: float = 15.0

    def attenuation_db_per_km(self, freq_hz=77e9, pol="v") -> float:
        """片道の減衰。70〜80 GHz の間だけ"""
        f = freq_hz / 1e9
        if not 70 <= f <= 80:
            raise ValueError(f"{f} GHz の表がない（70〜80 GHz）")
        if self.rate_mm_h <= 0:
            return 0.0
        i = 0 if pol == "h" else 2
        g = list(P838)
        k = np.exp(np.interp(f, g, [np.log(P838[x][i]) for x in g]))
        return float(k * self.rate_mm_h ** np.interp(f, g, [P838[x][i + 1] for x in g]))

    def two_way_loss(self, distance, freq_hz=77e9, pol="v"):
        """往復で残る電力の割合。distance = 片道の距離（m）"""
        return 10 ** (-2 * self.attenuation_db_per_km(freq_hz, pol) * np.asarray(distance, float) / 1e4)

    def _spectrum(self, dia):
        """雨粒の個数（個 / mm / m³）。合わせた雨の強さが rate_mm_h になる"""
        n = 8000 * np.exp(-4.1 * self.rate_mm_h ** -.21 * dia)
        rate = np.sum(n * np.pi / 6 * (dia * 1e-3) ** 3 * _fall(dia)) * (dia[1] - dia[0]) * 3.6e6
        return n * self.rate_mm_h / rate

    def reflectivity(self, freq_hz=77e9) -> float:
        """1 m³ の雨が跳ね返す強さ η（m²/m³）"""
        if self.rate_mm_h <= 0:
            return 0.0
        dia, _ext, back = _drops(freq_hz, self.temperature_c)
        return float(np.sum(self._spectrum(dia) * back) * (dia[1] - dia[0]))

    def mie_attenuation_db_per_km(self, freq_hz=77e9) -> float:
        """同じ雨粒の分布から計算した減衰。ITU の表との突き合わせ（計算の点検）に使う"""
        if self.rate_mm_h <= 0:
            return 0.0
        dia, ext, _back = _drops(freq_hz, self.temperature_c)
        return float(np.sum(self._spectrum(dia) * ext) * (dia[1] - dia[0]) * 4342.9)

    def fall_speed(self, freq_hz=77e9):
        """跳ね返りの強さで重みを付けた、雨粒の落ちる速さ (平均, 標準偏差) m/s"""
        if self.rate_mm_h <= 0:
            return 0.0, 0.0
        dia, _ext, back = _drops(freq_hz, self.temperature_c)
        w, v = self._spectrum(dia) * back, _fall(dia)
        mean = np.sum(w * v) / np.sum(w)
        return float(mean), float(np.sqrt(np.sum(w * (v - mean) ** 2) / np.sum(w)))


def load_weather(path):
    """天気の一覧 {名前: dict(title, rain=Rain, water_film_mm)}"""
    out = {}
    for name, w in json.loads(Path(path).read_text(encoding="utf-8"))["presets"].items():
        out[name] = dict(title=w["title"], water_film_mm=w["water_film_mm"],
                         rain=Rain(w["rain_mm_h"], *w.get("wind_enu_mps", [0.0, 0.0]), w.get("temperature_c", 15.0)))
    return out
