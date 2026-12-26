# FCTX-Isaac_Sim-A

[English](README.md) | **日本語**

NVIDIA Isaac Sim 6.0 向けに、外部アセット（Nucleus 等）に一切依存せず Python（OpenUSD `pxr` +
`PhysxSchema`）のみで構築した製造工程セルのサンプルです。ベルトコンベア搬送、外観検査
ガントリーによる OK/NG 判定、および 6 軸ロボットアーム＋平行グリッパーによる自動仕分け
（2×3 OK トレイ／中空 NG 回収ビン）を自己完結型で再現しています。

> 教育・シミュレーション用のサンプルです。実機での安全性は保証しません。

![自動外観検査・6軸ロボット ピック＆プレースのデモ](docs/media/demo.gif)

<sub>`Camera_Hero` 視点から RTX レンダリングで収録した一連の工程（コンベア搬送 → 外観検査 → 6軸ロボット仕分け、約2倍速）。</sub>

## 工程の概要

![工程セルの構成図](docs/media/overview_labeled.png)

| 工程 | コンポーネント | 内容 |
|---:|---|---|
| 01 | `Conveyor` | `PhysxSurfaceVelocityAPI` で `+X` 方向へ搬送（ガイドレール・ストッパーゲート・光電センサ付き） |
| 02 | `InspectionStation` | コンベアを跨ぐガントリー、下向きカメラ、LED リング照明、ステータス表示灯（緑: OK / 橙: NG） |
| 03 | `RobotCell` | 6 軸アーティキュレーションロボット（`joint_1`〜`joint_6`）＋平行グリッパー（`finger_left_joint` / `finger_right_joint`） |
| 04 | `OutputStations` | アルミ作業台＋2×3 仕切り `OK_Station` トレイ、内部中空・シュート付きの赤色 `NG_Station` 回収ビン |
| 05 | `ControlStation` | 制御盤、HMI パネル、非常停止ボタン、3 段アンドンタワー |

そのほか、安全ライン・ガラス防護柵付きの床、動的剛体ワーク 5 個（`0.35 kg`：コンベア上 3 個
［OK×2・NG×1］、OK トレイ内既存 2 個）、照明、プリセットカメラ 3 台（`Camera_Hero` /
`Camera_Inspection` / `Camera_RobotPickZone`）を含みます。

![3つのプリセットカメラ視点](docs/media/camera_views.png)

<sub>収録時の 3 カメラ視点比較：全体俯瞰（`Camera_Hero`）・検査カメラ真上（`Camera_Inspection`）・把持クローズアップ（`Camera_RobotPickZone`）。</sub>

## 検証結果

ヘッドレス検証（`.\run.bat --headless --max-seconds 60`）は終了コード `0`
（`PICK-AND-PLACE VERIFICATION PASSED`）で通過し、コンベア上のワーク **3 / 3（100%）** を
正確に仕分けました。

| ワーク | 検査判定 | 搬送先 | 最終位置 `(X, Y, Z)` [m] | 目標との誤差 |
|---|---|---|---:|---:|
| `Workpiece_Conveyor_01` | OK | OK トレイ スロット1 `(0.956, 0.336)` | `(+0.9568, +0.3353, +0.7950)` | `1.1 mm` |
| `Workpiece_Conveyor_02` | NG | NG 回収ビン `(-0.380, 0.480)` | `(-0.3814, +0.4801, +0.0200)` | `1.4 mm` |
| `Workpiece_Conveyor_03` | OK | OK トレイ スロット2 `(1.120, 0.336)` | `(+1.1206, +0.3353, +0.7950)` | `0.9 mm` |
| `Workpiece_Tray_01` | 既存 | 変更なし | `(+0.9600, +0.5000, +0.7950)` | `0.0 mm` |
| `Workpiece_Tray_02` | 既存 | 変更なし | `(+1.1200, +0.5000, +0.7950)` | `0.0 mm` |

- `Workpiece_Conveyor_02` の `NG` は仕分け失敗ではなく、デモ用に混入した不良品（赤橙色）ワークを
  正しく判定して NG 回収ビンへ投入できた結果です。
- OK トレイ内に最初から置かれている 2 個のワークは `0.0 mm` で静置を維持しました。

![仕分け完了後の状態](docs/media/result_after_sorting.png)

- [note 記事原稿](docs/note_article.md)

## 技術的なポイント

- **解析的 6 軸 IK（外部ライブラリ不要）**：肘上げ平面 2 リンク＋手首水平保持
  （`q2 + q3 + q4 = 0`）を実装し、全ウェイポイントで FK 誤差 `3.38e-16 m` 以下を達成しています。
- **ストッパーゲートとの干渉回避**：手首 `joint_6` を 90° 回転させてベルト幅方向（`±Y`）から
  把持し、`StopperGate`（`X = 0.50 m`）および後続ワークとのクリアランスを確保しています。
- **検査ガントリー支柱の回避**：NG ワーク搬送時は一旦アームを内側へ退避（Tuck）してから
  旋回する経由点を設け、支柱（`(-0.15, -0.06)`）への衝突を回避しています。
- **コンベア停止時のスリープ防止**：ピック中のベルト一時停止で後続ワークが PhysX のスリープ
  状態に入らないよう、搬送ワークに `sleepThreshold = 0.0` を設定しています。
- **安定した把持・解放**：把持中はキネマティック追従＋コリジョン一時無効化で安定搬送し、解放時に
  ダイナミック剛体（速度ゼロ）およびコリジョンを戻して重力で自然に着座させます。

## 必要環境

- NVIDIA Isaac Sim 6.0.1
- 動作確認：Windows 11 / RTX 5070 Ti 16GB / Core Ultra 7 265K / RAM 64GB

## はじめかた

1. リポジトリをクローンします。

```bash
git clone https://github.com/futurecortexlabs/FCTX-Isaac_Sim-A.git
cd FCTX-Isaac_Sim-A
```

2. 任意で環境チェックを実行します（Isaac Sim 起動不要）。

```powershell
python .\check_env.py
```

3. 自動ピック＆プレースを実行します（`ISAAC_PATH` / `ISAACSIM_PATH` / `C:\isaacsim` /
   `~/isaacsim` / Omniverse パッケージフォルダを自動検出します）。

```powershell
# Windows (PowerShell) - GUI 実行（run.bat のダブルクリックでも起動可能）
.\run.bat
# Windows (PowerShell) - ヘッドレス検証
.\run.bat --headless --max-seconds 60
# 初期カメラを変更して起動（Camera_Hero / Camera_Inspection / Camera_RobotPickZone）
.\run.bat --camera Camera_RobotPickZone
```
```bash
# Linux
chmod +x ./run.sh
./run.sh
./run.sh --headless --max-seconds 60
```

別の場所に Isaac Sim をインストールしている場合は、先に `ISAAC_PATH` を指定してください。

```powershell
# Windows (PowerShell)
$env:ISAAC_PATH = "D:\IsaacSim"
.\run.bat
```
```bash
# Linux
export ISAAC_PATH="/opt/isaacsim"
./run.sh
```

GUI モードでは指定したカメラ視点で自動起動し、仕分け完了後もウィンドウを閉じるまで表示を維持します。

4. `build_process_cell_usd.py` の寸法・コンベア速度・配置を変更した場合は、以下で
   `inspection_pick_place_cell.usd` を再生成できます（同梱の `pxr` / `PhysxSchema` は自動検出され、
   `--output` で出力先も指定可能です）。

```powershell
C:\isaacsim\kit\python\python.exe .\build_process_cell_usd.py
```

5. USD シーン単体を確認する場合は、Isaac Sim GUI の **File → Open** から
   `inspection_pick_place_cell.usd` を開いて **Play（▶）** を押してください。

## 構成

```text
FCTX-Isaac_Sim-A/
├── run.bat                         # ワンコマンド起動ランチャー（Windows）
├── run.sh                          # ワンコマンド起動ランチャー（Linux）
├── check_env.py                    # 標準ライブラリのみの環境チェック
├── build_process_cell_usd.py       # OpenUSD + PhysX シーン生成スクリプト
├── inspection_pick_place_cell.usd  # 生成済みの自己完結型 USD シーン（約 23 KB）
├── run_pick_and_place.py           # 検査判定・解析的 IK・自動仕分け制御
├── docs/
│   ├── media/                      # デモ GIF・RTX ドキュメント画像
│   └── note_article.md             # note 記事原稿（日本語）
├── README.md                       # ドキュメント（英語）
├── README.ja.md                    # ドキュメント（日本語）
├── LICENSE                         # MIT License
└── .gitignore
```

## ライセンス

コードは [MIT License](LICENSE) です。
