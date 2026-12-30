"""路面のミリ波の反射。

平らな面のフレネル反射（水の膜があれば 3 層）× 粗さで弱まる分 exp(−2 (k σ sinψ)²)。ψ = 路面とのなす角。
直接の道と、路面で 1 回跳ね返る道の 2 本を足し、強め合い・弱め合いを出す（2 波モデル）。
粗い面で散らばる成分、路面のうねり、勾配は扱わない。

誘電率と高さの差：V. Kurz et al., "Road Surface Characteristics for the Automotive 77 GHz Band",
Adv. Radio Sci. 19, 165–172 (2021), doi:10.5194/ars-19-165-2021, Table 1・2（76.7 GHz、乾いた路面）。
著者は、低騒音・透水の 2 種は粗さが限界に近く、値の信頼が低いと書いている。ほかの文献には 3.3 を使うものもあり、
値の幅は大きい。路面すれすれの角度では、どの値でも反射はほぼ全部になる。
★ 論文の「高さの差の平均」を σ（rms）として使っている。粗さの影響を大きめに見る側。
"""
from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from .rain import C, water_permittivity


@dataclass(frozen=True)
class Surface:
    name: str
    permittivity: complex
    rms_height_mm: float
    water_film_mm: float = 0.0
    temperature_c: float = 15.0

    def wet(self, film_mm: float) -> "Surface":
        return replace(self, water_film_mm=film_mm)

    def reflection(self, grazing_rad, freq_hz=77e9, pol="v"):
        """反射係数（複素数）。grazing_rad = 路面とのなす角、pol = 'v'（縦）か 'h'（横）"""
        sin, k = np.sin(np.asarray(grazing_rad, float)), 2 * np.pi * freq_hz / C
        cos2 = 1 - sin ** 2

        def y(eps):                                                   # 層ごとの縦の波数と、境界の条件に使う量
            q = np.sqrt(eps - cos2 + 0j)
            return q, (q / eps if pol == "v" else q)

        def r(a, b):
            return (a - b) / (a + b)

        _q, ground = y(self.permittivity)
        if self.water_film_mm > 0:
            qw, film = y(np.conj(water_permittivity(freq_hz, self.temperature_c)))    # 時間の向き exp(-iωt)（虚部が正）
            top, bottom = r(sin, film), r(film, ground)
            turn = np.exp(2j * k * qw * self.water_film_mm * 1e-3)
            flat = (top + bottom * turn) / (1 + top * bottom * turn)
        else:
            flat = r(sin, ground)
        return flat * np.exp(-2 * (k * self.rms_height_mm * 1e-3 * sin) ** 2)


SURFACES = {s.name: s for s in (
    Surface("asphalt_concrete", 8.6, .50), Surface("stone_mastic_8", 10.4, .80), Surface("stone_mastic_11", 8.3, .81),
    Surface("concrete", 4.46, .87), Surface("concrete_broomed", 4.34, .38),
    Surface("low_noise_asphalt", 2.52, 2.2), Surface("porous_concrete", 1.87, 2.2))}


def two_ray_power(surface: Surface, distance, h_sensor, h_target, freq_hz=77e9, pol="v"):
    """路面の反射がないときに比べた、往復の受信電力の倍率（0〜16）。distance = 水平の距離（m）"""
    d = np.asarray(distance, float)
    direct, bounce = np.hypot(d, h_target - h_sensor), np.hypot(d, h_target + h_sensor)
    rho = surface.reflection(np.arctan2(h_target + h_sensor, d), freq_hz, pol)
    # 道のりの差は直接引くと桁が落ちるので、式を変えて求める
    diff = 4 * h_target * h_sensor / (direct + bounce)
    return np.abs(1 + rho * np.exp(2j * np.pi * freq_hz / C * diff) * direct / bounce) ** 4
