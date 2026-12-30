# hakoniwa-simenv-data

Hakoniwaシミュレーションの「環境」を作るリポジトリです。物理（MuJoCo）・可視化
（Godot・ブラウザ・Mapray）・環境値の検索が**同じ座標と標高の契約**で同じ世界を
見られるよう、人が書く定義や公開データから各エンジン向けの資産を生成します。

扱う環境要素は次の5つです。

| 機能 | 入力 | 生成物と使う側 |
|---|---|---|
| [環境値モデル](#環境モデル) | Creatorモデル（風・温度・気圧・GPS強度の基本値と局所zone） | 実行モデル（area / property / link）。箱庭の環境アセットが位置から高速検索（AABB/BVH）してPDUで配る |
| [都市と地形](#plateau-city-pipeline) | PLATEAU CityGML（建物・TINRelief） | 建物MJCF・地形HField（MuJoCo）、GeoTIFF（Mapray）、標高格子（Three.js） |
| [センサー用環境ジオメトリ](#センサー用環境ジオメトリ) | OBB JSON（単一真実源） | env.xml（MuJoCoのレイ）とenv.tscn（Godot）の同じ箱のペア |
| [月面の地形と岩](#月面の地形と岩) | 月の極域DEM（GeoTIFF・極投影）、位置暦 | 地形タイル（MuJoCo HField・16bit高さ画像・共通標高格子）、岩の配置表（物理と絵で共有）、太陽・地球の向き |
| [道路・雨・路面の反射](#道路雨路面の反射) | 道路の定義JSON（中心線・車線・白線・ガードレール・柱・路面の材質）、天気のプリセット | 位置の計算（道に沿った距離 ⇔ ENU）、OBB JSON（→ env.xml / env.tscn）、ミリ波の路面反射・雨の減衰と跳ね返り |

![概要](docs/images/overview.png)

（図は`docs/images/make_overview.py`で描き直せます。）

## 主な機能

- JSON schemaに基づくCreatorモデルと実行モデル
- 基本環境と局所zoneによる風、温度、気圧、GPS強度の定義
- AABB/BVHを使った位置から環境値への高速検索
- 環境データの2D可視化
- ブラウザ用zone editor・mission editor
- PLATEAU CityGML建物の抽出、LOD1近似、OBB化、MJCF生成
- センサー用環境ジオメトリのペア生成（OBB JSON → MuJoCo env.xml ＋ Godot env.tscn）
- 既存MuJoCo機体モデルへの建物geom統合と検証manifest生成
- PLATEAU TINReliefから共通標高格子、MuJoCo HField、GeoTIFF生成
- 海上環境モデル（風・波浪スペクトル・潮流ベクトル・水深・潮位・視程・降雨）のスキーマおよび `Disturbance` PDU I/O (`ShipIO`)
- JONSWAPスペクトル・多成分Gerstner波の決定論的波面生成ライブラリ (Python `hakoniwa_envsim.wave` / C++ `wave_spectrum.hpp`)
- 代表海域プリセット（東京湾浦賀水道、瀬戸内海備讃瀬戸）の航路幾何・通航帯 (TSS)・動的潮流場モデル
- Mapray Building/DEM Datasetアップロードのplan・実行・状態記録
- Maprayの1回1,000ファイル制約に対応するCityGML/texture分割
- 月の極域DEMからの地形タイル切り出し、サイズ頻度分布による岩の配置、位置暦による太陽・地球の向き

## 責任範囲

このリポジトリが担当するもの:

- 環境モデルのschema、生成、検索、可視化
- CityGMLからシミュレーション資産への再現可能な変換
- MuJoCo、Three.js、Mapray間の座標・標高契約
- Mapray Cloudアップロードの安全なplanとクライアント処理

このリポジトリが担当しないもの:

- 機体（ドローン等）の物理計算と制御
- Mapray/Three.js/Leafletのブラウザ表示
- Hakoniwaシミュレーション全体の起動・終了管理
- PLATEAU原本やMapray Cloud Datasetの再配布権限
- Mapray Cloudの契約、費用、API Key/Organization Token管理

生成物の利用先:

- [`hakoniwa-geo-viewer`](https://github.com/hako-community/hakoniwa-geo-viewer)
- [`hakoniwa-web3d-drone`](https://github.com/hako-community/hakoniwa-web3d-drone)
- `hakoniwa-mujoco-sensor`（env.xml を mj_ray でセンシング）、`hakoniwa-godot-drone`（env.tscn を可視化）
- Hakoniwa/MuJoCo runtime

## ディレクトリ構成

```text
hakoniwa-simenv-data/
|- config/                            環境スキーマ定義 (area_properties.schema.json 等)
|- docs/images/                       READMEの図（overview.pngはmake_overview.pyで生成）
|- include/hakoniwa_envsim/           C++ 共通ヘッダー (wave_spectrum.hpp 等)
|- examples/datasets/                 サンプル環境モデルと生成例（lunar/ は月面の地形タイル）
|- examples/sensor_envs/              センサー用OBBジオメトリとenv.xml/env.tscnペア
|- examples/maritime/                 代表海域プリセット (浦賀水道・備讃瀬戸)・航路・潮流モデル
|- src/hakoniwa_envsim/
|  |- asset/                          船舶用 Disturbance PDU I/O (ship_io.py) 等
|  |- wave/                           決定論的波浪スペクトルエンジン (wave_spectrum.py)
|  |- road/                           道路の形・路面のミリ波反射・雨
|  |- creator/                        Creatorモデル変換
|  |- model/                          実行モデルローダー
|  |- fastsearch/                     AABB/BVH検索
|  |- visualizer2d/                   2D可視化
|  |- asset/                          Hakoniwa PDU統合
|  `- schemas/                        JSON schema
|- src/city_pipeline/                 CityGML/MJCF/terrain変換実装
|- examples/sensors/                  ミリ波レーダーの設定の見本
|- examples/road/                     道路の定義の見本と天気のプリセット
|- src/lunar_terrain/                 月面の地形タイル・岩の配置表・位置暦
|- src/gui/                           ブラウザ編集ツール
|- tools/
|  |- city_pipeline.py                Windows向け変換CLI
|  |- mapray_citygml_split.py         CityGML/texture分割
|  |- mapray_b3d_upload.py            Building Dataset操作
|  `- mapray_dem_upload.py            DEM Dataset操作
`- tests/                             unittest
```

## 必要環境

- Python 3.9以上
- 環境モデル機能: `requirements.txt`
- City pipeline: `requirements-city-pipeline.txt`
- 月面の地形と岩: `requirements-lunar.txt`
- MuJoCo検証時は`mujoco==3.9.0`
- Maprayアップロード時はMapray Organization Token

## クローンとセットアップ

```bash
git clone https://github.com/hako-community/hakoniwa-simenv-data.git
cd hakoniwa-simenv-data
python -m venv .venv
```

PowerShell:

```powershell
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install -r requirements.txt
```

City pipelineも利用する場合:

```powershell
pip install -r requirements-city-pipeline.txt
```

`requirements-city-pipeline.txt`は`requirements.txt`も読み込みます。

## 環境モデル

### Creatorモデルと実行モデル

人が直感的に書けるCreatorモデルから、シミュレーションで使う詳細な実行モデルを作り、
FastSearcherで位置から高速に引けるようにします。Visualizerで色や矢印に描いて確認できます。

![環境値モデルの流れ](docs/images/envsim_flow.png)

| レイヤ | 目的 | Schema |
|---|---|---|
| Creatorモデル | 人が編集する環境、grid、base、zones | `environment_model.schema.json` |
| 空間領域 | 3D AABBの集合 | `space_area.schema.json` |
| 環境プロパティ | 風、温度、気圧、GPS等 | `area_properties.schema.json` |
| リンク | areaとpropertyの対応 | `link.schema.json` |
| 境界（任意） | 地面、天井、壁 | `boundary.schema.json` |

Creatorモデルは次の構造を持ちます。

```json
{
  "version": "0.1",
  "meta": {
    "crs": "local-enu",
    "origin_latlon": [34.65436065, 135.16060138],
    "axis": "ENU"
  },
  "grid": {
    "min": [0.0, -6400.0, 0.0],
    "max": [4400.0, 0.0, 100.0],
    "cell_m": [200.0, 200.0, 100.0]
  },
  "base": {
    "wind": { "vector_ms": [4.0, 0.0, 0.0] },
    "temperature_C": 20.0,
    "pressure_atm": 1.0,
    "gps_strength": 1.0
  },
  "zones": []
}
```

zoneは`rect`または`circle`で範囲を定義し、`absolute`、`add`、`scale`、
`turbulence`、`vortex`等の効果を重ねます。詳細例は
`examples/datasets/kobe/environment_model.json`を参照してください。

### Creatorの実行

モジュール相対パスとサンプル設定のため、`src`から実行します。

```powershell
cd src
python -m hakoniwa_envsim.creator.creator `
  --infile ..\examples\datasets\kobe\environment_model.json `
  --outdir ..\examples\datasets\kobe\generated
cd ..
```

生成物:

- `area.json`
- `property.json`
- `link.json`

### 2D可視化

```powershell
cd src
python -m hakoniwa_envsim.visualizer2d.cli `
  --config ..\examples\datasets\kobe\kobe.plot2d.json
cd ..
```

`overlay_map`を有効にすると、contextily経由で指定した地図providerへアクセスします。
providerの利用条件とattributionに従ってください。

### ブラウザ編集ツール

`src/gui/`には次の静的ツールがあります。

- `env_sim_launcher.html`
- `zone_editor.html`
- `mission_editor.html`

```powershell
python -m http.server 18081 --bind localhost --directory src\gui
```

```text
http://localhost:18081/env_sim_launcher.html
```

## PLATEAU city pipeline

### 建物CityGMLからMJCFを生成

```powershell
python tools\city_pipeline.py convert `
  --input <展開済みCityGMLルート> `
  --scenario <city-pipeline.json> `
  --output <生成先> `
  --collide drone
```

入力は`udx/`を直下に持つ展開済みPLATEAU CityGMLです。scenario JSONで次を管理します。

- 原点と座標参照系
- 南北・東西の抽出範囲
- MuJoCo軸契約
- 壁厚、形状近似、衝突bit
- 基準機体MJCF

`citygml.measured_height_ids`へ建物IDを明示すると、その建物だけLOD1上端より
`bldg:measuredHeight`を優先した衝突プロキシを生成できます。塔など、LOD1が低層の
基壇だけを表し、実形状の高さがLOD2/LOD3に収録される地物向けです。

主な生成物:

- `buildings-lod1.json`
- `buildings-obb.json`
- `buildings.xml`
- 統合済み`drone.xml`
- SHA-256、件数、座標照合を含むmanifest

### PLATEAU TINReliefから共通地形を生成

```powershell
python tools\city_pipeline.py terrain `
  --input <展開済みCityGMLルート> `
  --scenario <city-pipeline.json> `
  --output <生成先>
```

一つのTINRelief入力から次を生成します。

- `terrain-mapray.tif`: Mapray DEM入力用、EPSG:4326/Float32
- `terrain.hfield`: MuJoCo HField
- `terrain-grid.json`: Three.jsとブラウザ判定用標高格子
- `drone-terrain.xml`: HField統合MJCF
- `terrain-manifest.json`: 入力、座標、統計、検証結果

MuJoCo/Three.jsは`modelHeightsM`、Maprayだけが
`modelHeightsM + zBaselineM`を絶対標高として使用します。

## 広域AOIのdry-run

`wide-area-plan`は、運航GeoJSONの境界とローカルPLATEAU原本を照合し、
対象GML・texture量、AOI寸法、Mapray Dataset分割の下限、未充足coverageをJSONへ出力します。
ファイル抽出やMapray Cloud更新は行いません。

```powershell
python tools\city_pipeline.py wide-area-plan `
  --config runtime\windows\scenarios\shibuya\wide-area-5km.json `
  --output runtime\windows\generated\shibuya\wide-area-plan.json
```

`ready_for_mapray_upload`が`false`の場合は、`blocking_reasons`に示された自治体データ等を
追加して再実行します。`minimum_dataset_count_before_citygml_split`はファイル数制約だけを
用いた下限であり、texture参照を保つCityGML分割後は増える場合があります。

## Mapray Cloudツール

`.env.example`を`.env`へコピーし、Organization Tokenをローカルに設定します。
`.env`はGit管理外です。

```dotenv
MAPRAY_ORGANIZATION_TOKEN=your-organization-token
```

### Building Dataset

最初に外部状態を変更しない`plan`を実行します。

```powershell
python tools\mapray_b3d_upload.py plan --input <CityGMLディレクトリ>
```

1,000ファイルを超える場合:

```powershell
python tools\mapray_citygml_split.py `
  --input <textured-citygml.gml> `
  --output <chunk出力先>
```

明示的に新規Datasetを作成する場合:

```powershell
python tools\mapray_b3d_upload.py upload `
  --input <chunk-001> `
  --name <dataset-name> `
  --state <state.json> `
  --wait
```

### DEM Dataset

```powershell
python tools\mapray_dem_upload.py upload `
  --input <terrain-mapray.tif> `
  --name <dataset-name> `
  --wait
```

アップロードコマンドはMapray Cloudに新しい外部状態を作ります。実行前に対象Organization、
保存量、名称、attributionを確認してください。Tokenと署名付きURLはstateへ保存しません。

## センサー用環境ジオメトリ

センシング用途の環境ジオメトリを、**単一真実源のOBB JSON**（ENU: x=East, y=North, z=Up）から
2つのエンジン向けに**ペア生成**します。旧 `hakoniwa-envsim-sensor` を廃止し本リポジトリへ統合したものです。

```
OBB JSON（単一真実源）
  ├─ obb2mjcf  → env.xml   … hakoniwa-mujoco-sensor が mj_ray でセンシング
  └─ obb2godot → env.tscn  … hakoniwa-godot-drone が可視化
```

両出力は定義上**同一の箱**になります（座標変換は `conventions.py` に集約）。

| パス | 内容 |
|---|---|
| `src/city_pipeline/conventions.py` | 座標規約・z正規化・OBB→Godot変換・角点計算・MJCF/TSCNパーサ |
| `src/city_pipeline/obb2godot.py` | OBB JSON → Godot `.tscn`（BoxMesh＋BoxShape3D の StaticBody3D `body_<id>`） |
| `src/city_pipeline/build_pair.py` | OBB JSON → env.xml（obb2mjcf 呼出）＋ env.tscn を一括生成 |
| `src/city_pipeline/actors.py` | 生成済み env.xml に free joint の動的ACTOR body を追加／表示専用ジオメトリを除去 |
| `examples/sensor_envs/` | サンプル OBB（`simple_room` = 床+4壁+柱、`open_field` = 地面のみ）と生成物 `generated/` |
| `tests/test_pair_consistency.py` | env.xml と env.tscn の角点一致を検証（yaw含む） |

```bash
# OBB JSON から env.xml + env.tscn を生成
PYTHONPATH=src/city_pipeline python3 -m build_pair \
  --inp examples/sensor_envs/simple_room/simple_room.obb.json \
  --out-xml /tmp/env.xml --out-tscn /tmp/env.tscn

# 動く物体（ACTOR）を追加。free joint なので qvel が書けて Doppler が出る
PYTHONPATH=src/city_pipeline python3 -m actors \
  --xml /tmp/env.xml --out /tmp/env_actors.xml --actor drone2

# 表示専用ジオメトリ: Godot は描くがセンシング世界からは除去（地面反射でレーダーが埋まるのを防ぐ）
PYTHONPATH=src/city_pipeline python3 -m actors \
  --xml /tmp/env.xml --out /tmp/env_nofloor.xml --actor drone2 --drop ground

# 整合性テスト
python3 tests/test_pair_consistency.py
```

`actors.py` が **mocap body ではなく free joint** を使うのは、MuJoCo の `mj_objectVelocity` が
mocap body には速度 0 を返し、レーダーの Doppler が出なくなるためです。

| フレーム | 軸 |
|---|---|
| OBB JSON（単一真実源） | ENU: x=East, y=North, z=Up |
| MuJoCo（obb2mjcf） | X=North, Y=West(-East), Z=Up |
| Godot（obb2godot） | X=East, Y=Up, Z=North |

## 月面の地形と岩

月の極域DEMから地形タイルを1つ切り出し、物理（MuJoCo）と絵（Unreal・Godotなど）が**同じ点で同じ高さ**、
**同じ岩**を持てるようにします。車両のモデルやエンジンの場面は使う側で作ります。

```powershell
pip install -r requirements-lunar.txt
python src\lunar_terrain\dem_fetch.py                                       # deps\dem\ へ取得・SHA256照合（src\lunar_terrain\dem.lock.json）
python src\lunar_terrain\dem_tile.py --name lola_site01_t01 --center -16250 -11750 --size 2000
python src\lunar_terrain\sun_ephem.py --fetch                               # deps\ephem\ へNAIFのカーネル（ephem.lock.json）
python src\lunar_terrain\sun_ephem.py examples\datasets\lunar\lola_site01_t01 --scan 2026-10-18 30   # 30日分の太陽・地球の高度と方位
python src\lunar_terrain\sun_ephem.py examples\datasets\lunar\lola_site01_t01 --utc 2026-10-31T15:00:00Z
python src\lunar_terrain\crater_field.py examples\datasets\lunar\lola_site01_t01                  # 小クレータの配置表（岩より先に）
python src\lunar_terrain\rock_field.py examples\datasets\lunar\lola_site01_t01                    # 岩の配置表（小クレータのある地面に置く）
python src\lunar_terrain\crater_field.py examples\datasets\lunar\lola_site01_t01 --fine           # 細かい格子（0.5 m・git管理外・数秒）
```

タイルのフォルダ（`examples/datasets/lunar/<name>/`）:

| ファイル | 中身 | 使う側 |
|---|---|---|
| `<name>.grid.json` | 共通標高格子の契約（投影・原点の緯度経度と標高・解像度・高さの範囲・北の向き・出典・各エンジンの倍率） | すべて |
| `<name>.hf.bin` | MuJoCoのHField（int32 nrow, int32 ncol, float32高さ[m]。行0 = −y） | 物理 |
| `<name>.height16.png` | 16bit高さ画像（上の行 = +y。倍率は`grid.json`の`unreal`） | Unreal Landscapeなど |
| `<name>.sun.json` | 原点から見た太陽・地球の高度・方位・局所座標の向き・照度（地球照を含む） | 描画の平行光源 |
| `<name>.rocks.json` | 岩の配置表（楕円体の中心・半径・向き、絵のメッシュ） | 物理と絵 |
| `<name>.craters.json` | 小クレータ（直径2〜20 m）の配置表（中心・直径・深さ・縁の高さ） | 物理と絵 |
| `<name>.fine.hf.bin`・`.fine.json` | 細かい格子（0.5 m。5 mのHFieldを同じ三角形で補間＋小クレータ）。**git管理外**（配置表とHFieldから`--fine`で作り直す） | 物理と絵 |

座標の約束:

- 局所座標 = 極投影の(X − X0, Y − Y0)、高さ = 標高 − 原点の標高。右手系・z上。
- ★ 極投影の+yは北ではない。原点での北（緯度が増える向き。南極では極から遠ざかる向き）は`grid.json`の`north_dir_local`。
  太陽・地球の方位はこれで局所座標に回す（`sun_ephem.py`）。
- 極投影の縮尺のずれ（南緯89°で1.0001程度）は2 kmで0.2 m未満なので無視し、`grid.json`に記録する。

岩:

- 大きさはGolombek–Rappのサイズ頻度モデル（岩が覆う面積の割合`k`。既定1%）、位置は一様（種を固定）。
  地面の高さと傾きは、小クレータの配置表があれば細かい格子から、無ければタイルのHFieldだけのMJCFにMuJoCoのレイを当てて取る（どちらも物理と同じ高さ）。
- 岩は楕円体。物理は楕円体そのもの、絵は同じ楕円体を平面で削った割れ面と凹凸のメッシュ（半径の20%以内。折れ角25°より大きい辺は頂点を分けて角を出す）。
  MuJoCoのメッシュはgeomごとに大きさを変えられないため、楕円体にしておくと、使う側が車両の近くの岩だけを入れ替えて物理に持てる。
- 2 km四方・`k` = 1%・直径0.2 m以上で約2.8万個。全部をMuJoCoに固定のgeomとして入れると遅い（1万個で1ステップ約0.1 ms増）。

小クレータ:

- 5 mのDEMに無い直径2〜20 mのクレータを合成する（このタイルの場所には実測の細かい地形〔LROC NAC DTM〕が無い）。
  数は小さいクレータの平衡分布 N(>D) = f_eq·1.54·D⁻² [個/m²]（1.54 D⁻²は幾何学的な飽和。f_eqはGault 1970で1〜10%、Xiao & Werner 2015で0.7〜3.9%。既定3%）。
  2 km四方で約4.5万個。形はお椀と縁（深さ/直径 0.03〜0.2、新しいものはPike 1977の0.2。縁の高さ = 深さの0.18倍）、重なりは足し合わせる。
- 高さの約束：細かい格子の各点 = 5 mのHFieldをMuJoCoと同じ三角形（各マスを(0,0)–(1,1)の対角で切る）で補間した高さ ＋ クレータ。
  物理と絵はこの格子を同じ向きの三角形で使う。物理は車両の周りだけを持ち、走るにつれて入れ替える（使う側）。

出典: NASA PGDA, LOLA 5 m/px DEM of south pole landing sites — Barker, M. K., et al. (2021), *Planetary and Space Science* 203, 105119,
doi:10.1016/j.pss.2020.105119。位置暦はNASA NAIFのDE440系カーネル。岩のサイズ頻度はGolombek, M. P., and Rapp, D. (1997),
*J. Geophys. Res.* 102(E2), 4117–4129。

## 道路・雨・路面の反射

道路を1つの定義JSONに書き、位置の計算・物理・絵が同じ道路を使えるようにします（`src/hakoniwa_envsim/road`、numpyだけで動きます）。

```powershell
$env:PYTHONPATH = "src"
python -m hakoniwa_envsim.road examples\road\highway_curve.road.json out.obb.json    # OBB JSON（ENU、路面の上の面が z = 0）
python src\city_pipeline\build_pair.py --inp out.obb.json --out-xml env.xml --out-tscn env.tscn
```

```python
from hakoniwa_envsim.road import SURFACES, load_road, load_weather, two_ray_power
road = load_road("examples/road/highway_curve.road.json")
x, y, heading = road.pose(s=200.0, d=-3.5)          # 道に沿って200 m、中心線から右へ3.5 m
w = load_weather("examples/road/weather.json")["heavy_rain"]
w["rain"].two_way_loss(100.0)                       # 100 m先まで往復して残る電力の割合
w["rain"].reflectivity()                            # 雨1 m³の跳ね返りの強さ [m²/m³]
two_ray_power(SURFACES["asphalt_concrete"].wet(w["water_film_mm"]), 100.0, 0.6, 1.0)   # 路面の反射による往復電力の倍率
```

| ファイル | 中身 |
|---|---|
| `examples/road/*.road.json` | 道路の定義（形は`schemas/road.schema.json`）。`highway_straight`＝直線1.2 km、`highway_curve`＝緩和曲線つきの半径300 mの左右のカーブ。実在の道路ではない |
| `examples/road/weather.json` | 天気（晴れ・やや強い雨・非常に激しい雨）。雨の強さ、風、路面の水の膜 |
| `examples/sensors/mmwave_radar.json` | 車載ミリ波レーダー（FMCW、77 GHz）の設定の見本。説明用の値で、特定の製品のものではない。`load_radar()`で読むと、距離・速さの細かさと上限も求まる |
| `road/alignment.py` | (s, d) ⇔ ENU、ガードレールで1回跳ねる道（`Road.mirror()`）、柱の一覧、OBB JSON |
| `road/surface.py` | 路面のミリ波反射（フレネル反射・水の膜・粗さ、2波モデル） |
| `road/rain.py` | 雨の減衰（ITU-R P.838-3、30〜80 GHz）と跳ね返り（Marshall–Palmerの粒の分布 × Mie散乱）、水しぶき（`Spray`）、センサ表面の水の膜（`film_loss_db()`） |

- ★ `build_pair`は全体の一番低い所をz = 0にそろえるので、`env.xml`・`env.tscn`では路面の上の面が z = 0.1 になる（舗装の厚さ0.1 m）。
- 雨粒から計算した減衰は、ITUの表と3割以内で合う（5〜60 mm/hで +3〜+21%）。実測との比較はしていない。
- 水の膜の減り方は、77 GHzの公開の値（0.10 mmで7.22 dB、0.80 mmで27.46 dB、[Electronics 15(23), 5494](https://www.mdpi.com/2079-9292/15/23/5494)）と1 dB以内で合う。むらのない膜の場合で、水滴の場合は扱わない。
- 路面の誘電率と粗さは V. Kurz et al., *Adv. Radio Sci.* 19, 165–172 (2021), doi:10.5194/ars-19-165-2021 の測定値。文献によって値の幅が大きい。
- 扱わないもの：坂・片勾配、路面で散らばる成分、2回以上の跳ね返り、雪・霧。水しぶきの水の量と粒の大きさ、水の膜の厚さ、ガードレールで弱まる量（`mmwave_loss_db`、6 dB）は置いた値で、実測ではない。

## テスト

基本機能:

```powershell
python -m unittest discover -s tests -v
```

道路のテスト（`tests/test_road.py`）はnumpyだけで動きます。
City pipelineのテストには`requirements-city-pipeline.txt`の依存関係が必要です。
月面の地形のテスト（`tests/test_lunar_terrain.py`）には`requirements-lunar.txt`の依存関係が必要です（DEMの取得は不要）。

Schemaを単独検証する場合は、任意で`check-jsonschema`を利用できます。

```powershell
check-jsonschema `
  --schemafile src\hakoniwa_envsim\schemas\environment_model.schema.json `
  examples\datasets\kobe\environment_model.json
```

## データと秘密情報

- `.env`、Organization Token、署名付きURLをコミットしない。
- PLATEAU原本、巨大ZIP、生成途中ディレクトリを安易にGitへ追加しない。
- 生成物には入力、範囲、座標契約、checksum、attributionを記録する。
- Mapray CloudのDataset作成・更新・削除は明示的な確認後に行う。
- PLATEAU、地図provider、Mapray Cloudの利用条件は各公開元に従う。

## 関連資料

- [Hakoniwa Lab - envsim 全体像説明](https://www.docswell.com/s/kanetugu2015/KJQD2M-hakoniwalab-envsim)
- [PLATEAU](https://www.mlit.go.jp/plateau/)
- [Mapray](https://mapray.com/)

## ライセンス

このリポジトリのプロジェクトコードは
[PolyForm Noncommercial License 1.0.0](./LICENSE)で提供します。商用利用は
ライセンサーとの別途契約が必要です。

Python依存パッケージはリポジトリへ同梱せず、利用者が各公開配布元から
インストールします。それぞれのパッケージ、PLATEAUデータ、地図provider、
Mapray Cloudには各公開元のライセンスと利用条件が適用されます。
