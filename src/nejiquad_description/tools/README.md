# nejiquad_description/tools

`meshes/*.stl` と `urdf/inertial.xacro` は Fusion のアセンブリ **Quadruped_v1_assembly_C2** から
生成している(手で編集しない)。部品やアセンブリを変えたら作り直す。

## 手順

1. Fusion で `Quadruped_v1_assembly_C2` を開き、Fusion MCP の script(TypeScript, `readOnly: true`)で
   `fusion_export_bodies.ts` を 4 回(FL / RL / BODY / PLAT、ファイル先頭のコメント参照)と
   `fusion_export_servos.ts` を 1 回実行し、結果 JSON を 1 つのフォルダに保存する。
   読むだけでモデルは変更しない。
2. `pip install numpy scipy trimesh shapely mapbox_earcut fast-simplification`
3. `python3 build_description.py <exportフォルダ> ..`

## 前提・推定値(build_description.py の先頭)

| 項目 | 値 | 根拠 |
|:---|:---|:---|
| 印刷部品の実効密度 | 0.95 g/cm³ | PLA 1.24 g/cm³ の約 77 %(インフィル込みの推定。部品を量れば直せる) |
| DS3218 | 60 g | カタログ値。形状は自作の簡易モデル(寸法だけ CAD を参照) |
| サーボホーン | 5 g | 推定。簡易モデル |
| M3 ボルト・ナット | 1 脚約 53 g、胴体 20 g | BOM の本数から推定 |
| 電装(Pi 5、PCA9685+台座、XIAO、配線) | 130 g | 推定。LD19(未搭載)とバッテリー(未搭載)は含めない |

合計は約 2.45 kg(2026-12-17 時点)。実機を量ったら密度・電装の値を合わせて作り直す。

- 右脚(FR/RR)の部品は左脚(FL/RL)を鏡映して作る(Fusion 上も鏡像で体積が同じ)。
- 印刷部品のメッシュは Fusion の表示用メッシュを使い、6000 三角形を超えるリンクは 45 % 間引く。
- サーボ・ホーンの位置は Fusion の各オカレンスの配置そのまま(ホーンの 1.2 mm 浮きも反映)。
- リンク座標系: base_link = 股ピッチ軸の高さ(地面から 181.6 mm)、hip = ロール軸、
  thigh = ピッチ軸(足の面)で大腿方向に回転、shank = 膝軸。関節 0 = CAD の姿勢 = 全サーボ 1500 µs。
