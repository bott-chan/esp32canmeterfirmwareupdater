# Toyota / Daihatsu GR Copen（LA400A / LA400K 5MT・KF-VET）専用 有線CANメーター＆データロガー
### Waveshare ESP32-S3-Touch-LCD-4.3B（800×480 静電容量式マルチタッチ液晶・ケース付）

トヨタ コペン GR SPORT（**LA400A / LA400K・KF-VET 658cc ターボ・5速MT**）の **OBD-IIポート（ISO 15765-4 CAN: 500kbps）** から車両データを取得し、**USB Type-C給電（5V）** で動作する専用マルチ機能CANメーター＆21ch microSDデータロガーです。

起動直後の初期画面として **R35 GT-R スタイル 5連アナログ＆MFDメーター（GRロゴ入り）** を搭載し、さらに **`STREET 1/2`・`SPORT`・`ANALOG`・`CAN`** に加え、R56 ESP32-S3版ベースの **4輪速＆Gセンサー（`CHASSIS & G-FORCE`）タブ** を搭載した全7画面構成です。

---

## 1. 本システムの特徴

### 1-1. GRコペン（LA400A / LA400K 5MT / KF-VET）最適化
- **KF-VET（658cc インタークーラーターボ）対応スケール＆シフトランプ**:
  - **R35スタイル起動画面（`[1: R35 GR]`）**: 0〜180 km/h スピードメーター、0〜8×1000 r/min タコメーター（7,000rpm〜レッドゾーン）、水温（50〜130℃）、ブースト（-1.0〜+2.0 bar）、吸気温（0〜80℃）、中央MFD（ギア・デジタル車速・6,800rpm以上で点灯する `SHIFT` インジケーター）、右下GRエンブレムを常設ドック上に配置。
  - **シフトインジケーター（5MT / 7,500rpmレブ対応）**:
    - **5,500 rpm**: シフトLED点灯開始
    - **6,500 rpm**: ピークパワー警告（イエロー）
    - **6,800 rpm**: R35 MFD `SHIFT` ランプ点灯
    - **7,000 rpm**: **全赤フラッシュ点滅**（7,500rpm燃料カット直前）
    - **冷間時（水温65℃未満）**: 暖気中は **3,800〜4,500rpm** で冷間リミット警告。
- **LA400 5MT ギア判定（ファイナル 5.545 / 165/50R16）**:
  - 1速: 3.181 / 2速: 1.842 / 3速: 1.250 / 4速: 0.916 / 5速: 0.750 の各段を回転数と車速の比率から自動判定（`1`〜`5` / `N` / `R`）。

### 1-2. 7つの表示画面モード（左下ボタンで順次切替）
1. **`[1: R35 GR]` R35 スタイル GR クラスター（初期起動画面）**: 5連アナログメーター ＋ MFDギア・車速・SHIFTランプ ＋ GRロゴ ＋ 下部4ボタンドック。
2. **`[2: STREET 1]` Defi DSDF風 リボンタコメーター**: 水温・車速・ブースト・ギア・カスタム1枠。
3. **`[3: STREET 2]` 3列マルチストリート表示**: 水温・ブースト・油温・ギア・車速 ＋ タップ変更可能な5枠。
4. **`[4: SPORT]` 2×3 スパークライン・マトリクス**: 6スロットに直近10Hz波形トレンドとピーク値を表示（タップで16chから変更可能）。
5. **`[5: ANALOG]` 3連 7セグデジタル＋アナログポッド**: ブースト・水温・吸気温（タップで変更可能）＋ アクセル・ブレーキ・水温・油温カード。
6. **`[6: CHASSIS]` 4輪速＆Gセンサーモニター（R56 S3仕様）**: 左側に2Dシャーシ図＋4輪速度（FL/FR/RL/RR）＋ステアリング舵角・車速、右側に1.5G/0.75Gフリクションサークル（Gトレイル・横G/前後G・ピークG）を表示。
7. **`[7: CAN]` CAN BUS モニター**: 受信中の生CAN ID、DLC、HEXデータ、フレーム数をリアルタイム表示。

### 1-3. 配線＆給電（Waveshare ESP32-S3-Touch-LCD-4.3B）
- **電源**: USB Type-C ケーブル（5V / 2.0A以上）のみ接続。**背面端子台の `VIN` や OBD-II Pin 16（+12V）は接続しないでください。**
- **CAN信号**: OBD-II **Pin 6（CAN-H）→ `CANH`**、**Pin 14（CAN-L）→ `CANL`**（500kbps）。
- **通信仕様**: ISO 15765-4 CAN（11-bit / 500kbps）の `0x7DF`→`0x7E8`（RPM / 車速 / MAPブースト / 水温 / 吸気温 / スロットル / 点火時期 / バッテリー電圧）および各車両CANフレームに対応。実車接続時は自動的にDEMOモードを終了し実車データへ切り替わります。

---

## 2. ディレクトリ構成

- [`ESP32CANmeter/include/copen_can_decoder.h`](ESP32CANmeter/include/copen_can_decoder.h) : GRコペン LA400A/LA400K 5MT CAN & OBD-IIデコーダ、ギア判定、DEMOシミュレーション
- [`ESP32CANmeter/include/gr_logo_bitmap.h`](ESP32CANmeter/include/gr_logo_bitmap.h) : R35画面右下用のGRエンブレムRGB565ビットマップ（108×58）
- [`ESP32CANmeter/include/board_waveshare_43b.h`](ESP32CANmeter/include/board_waveshare_43b.h) : Waveshare 4.3B 専用ハードウェア定義（TWAI `GPIO15/16`、CH422G、LovyanGFX ST7262 VSync）
- [`ESP32CANmeter/include/sd_logger.h`](ESP32CANmeter/include/sd_logger.h) : 21ch テレメトリCSV（`/copen_telemetry_XXX.csv`）＆生CAN CSV（`/copen_can_raw_XXX.csv`）ロガー＆再生
- [`ESP32CANmeter/src/main.cpp`](ESP32CANmeter/src/main.cpp) : メーター本体ファームウェア（全7画面モード、1.8秒オープニングスイープ、FreeRTOSタスク）
- [`ESP32CANmeter/src/atoms3_copen_sim_tx.cpp`](ESP32CANmeter/src/atoms3_copen_sim_tx.cpp) : M5Stack ATOMS3 Lite 用 卓上CAN＆OBD-IIシミュレーター送信機
- [`ESP32CANmeter/simulator/index.html`](ESP32CANmeter/simulator/index.html) : PCブラウザ用 800×480 実寸シミュレーター（全7画面対応）
- [`ESP32CANmeter/platformio.ini`](ESP32CANmeter/platformio.ini) : PlatformIO ビルド設定（`waveshare_esp32s3_43b` / `atoms3_lite_copen_can_sim`）

---

## 3. ビルド＆書き込み手順（PlatformIO）

1. VS Code で `CANmeterforGRCopen/ESP32CANmeter` フォルダを開きます。
2. 環境が **`env:waveshare_esp32s3_43b`** であることを確認し、USB Type-C 接続後に **Upload（`→`）** を実行します。
3. コマンドラインからビルドする場合：
   ```powershell
   pio run -d CANmeterforGRCopen\ESP32CANmeter
   ```
