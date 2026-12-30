"""雨のミリ波への影響：減衰と、雨粒からの跳ね返り。

- 減衰：ITU-R P.838-3 の表（γ = k R^α、30〜80 GHz、縦・横の偏波、水平の道）
- 跳ね返り：雨粒の大きさの分布（Marshall–Palmer、N0 = 8000 /mm/m³、Λ = 4.1 R^-0.21 /mm）× 球の Mie 散乱。
  この分布はそのままだと指定より 1〜2 割強い雨になるので、落下速度と合わせて R mm/h ちょうどになるよう個数を直す
- 水の誘電率：二重デバイ模型（ITU-R P.840 の式）
- 水しぶき（Spray）：前の車の後ろにできる細かい水滴の雲。粒の大きさと、1 m³ に含む水の量を決めると、減衰と跳ね返りが出る
- センサ表面の水の膜（film_loss_db）：むらのない膜を電波がまっすぐ通るときの減り方
粒は球とし、多重散乱・ひょう・雪は扱わない。水しぶきの水の量・形と、膜の厚さは、実測ではなく使う側が決める値。
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

import numpy as np

C = 299_792_458.0
#             GHz: (kH, αH, kV, αV)   ITU-R P.838-3 Table 5
P838 = {30: (.2403, .9485, .2291, .9129), 31: (.2588, .9392, .2465, .9055), 32: (.2778, .9302, .2646, .8981), 33: (.2972, .9214, .2833, .8907),
        34: (.3171, .9129, .3026, .8834), 35: (.3374, .9047, .3224, .8761), 36: (.3580, .8967, .3427, .8690), 37: (.3789, .8890, .3633, .8621),
        38: (.4001, .8816, .3844, .8552), 39: (.4215, .8743, .4058, .8486), 40: (.4431, .8673, .4274, .8421), 41: (.4647, .8605, .4492, .8357),
        42: (.4865, .8539, .4712, .8296), 43: (.5084, .8476, .4932, .8236), 44: (.5302, .8414, .5153, .8179), 45: (.5521, .8355, .5375, .8123),
        46: (.5738, .8297, .5596, .8069), 47: (.5956, .8241, .5817, .8017), 48: (.6172, .8187, .6037, .7967), 49: (.6386, .8134, .6255, .7918),
        50: (.6600, .8084, .6472, .7871), 51: (.6811, .8034, .6687, .7826), 52: (.7020, .7987, .6901, .7783), 53: (.7228, .7941, .7112, .7741),
        54: (.7433, .7896, .7321, .7700), 55: (.7635, .7853, .7527, .7661), 56: (.7835, .7811, .7730, .7623), 57: (.8032, .7771, .7931, .7587),
        58: (.8226, .7731, .8129, .7552), 59: (.8418, .7693, .8324, .7518), 60: (.8606, .7656, .8515, .7486), 61: (.8791, .7621, .8704, .7454),
        62: (.8974, .7586, .8889, .7424), 63: (.9153, .7552, .9071, .7395), 64: (.9328, .7520, .9250, .7366), 65: (.9501, .7488, .9425, .7339),
        66: (.9670, .7458, .9598, .7313), 67: (.9836, .7428, .9767, .7287), 68: (.9999, .7400, .9932, .7262), 69: (1.0159, .7372, 1.0094, .7238),
        70: (1.0315, .7345, 1.0253, .7215), 71: (1.0468, .7318, 1.0409, .7193), 72: (1.0618, .7293, 1.0561, .7171), 73: (1.0764, .7268, 1.0711, .7150),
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
        """片道の減衰。30〜80 GHz の間だけ"""
        f = freq_hz / 1e9
        if not 30 <= f <= 80:
            raise ValueError(f"{f} GHz の表がない（30〜80 GHz）")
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


@dataclass(frozen=True)
class Spray:
    """車が巻き上げる水しぶき。粒の大きさは平均 mean_mm の指数分布（0.05〜2 mm）"""
    water_g_m3: float = 0.0
    mean_mm: float = 0.2
    temperature_c: float = 15.0

    def _sums(self, freq_hz):
        dia, ext, back = _drops(freq_hz, self.temperature_c)
        n = np.where(dia <= 2.0, np.exp(-dia / self.mean_mm), 0)
        n = n * self.water_g_m3 / np.sum(n * np.pi / 6 * (dia * 1e-3) ** 3 * 1e6)            # 個 / m³
        return float(np.sum(n * ext)), float(np.sum(n * back))

    def attenuation_db_per_m(self, freq_hz=77e9) -> float:
        """片道の減衰"""
        return 4.3429 * self._sums(freq_hz)[0]

    def reflectivity(self, freq_hz=77e9) -> float:
        """1 m³ が跳ね返す強さ（m²/m³）"""
        return self._sums(freq_hz)[1]


def film_loss_db(film_mm, freq_hz=77e9, temperature_c=15.0) -> float:
    """空気の中の、むらのない水の膜を 1 回通るときの減り方（反射と吸収の合計、dB）。覆いの材料の影響は含まない"""
    if film_mm <= 0:
        return 0.0
    m = np.sqrt(np.conj(water_permittivity(freq_hz, temperature_c)))
    r, turn = (1 - m) / (1 + m), np.exp(2j * np.pi * freq_hz / C * m * film_mm * 1e-3)
    return float(-20 * np.log10(abs((1 - r ** 2) * turn / (1 - r ** 2 * turn ** 2))))


def load_weather(path):
    """天気の一覧 {名前: dict(title, rain=Rain, water_film_mm)}"""
    out = {}
    for name, w in json.loads(Path(path).read_text(encoding="utf-8"))["presets"].items():
        out[name] = dict(title=w["title"], water_film_mm=w["water_film_mm"],
                         rain=Rain(w["rain_mm_h"], *w.get("wind_enu_mps", [0.0, 0.0]), w.get("temperature_c", 15.0)))
    return out
