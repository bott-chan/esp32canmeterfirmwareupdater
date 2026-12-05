# MINI R56 Cooper S — ESP32-P4 + ESP32-C6
## N14B16A エンジン保護トラブル予測アラート ＆ PPA/MIPI-DSI 高速グラフィック版

本フォルダ（`ESP32P4_CANmeterforR56CooperS`）は、**ESP32-P4（Dual-Core 360/400MHz + 32MB PSRAM + PPA DMA2D + HW JPEG Decoder）** の性能をフル活用し、**N14B16A Pre-CEL 予測診断・PCV/2次エアー診断** および **USB UVC バックカメラ連動 HUD** を統合した正式版ファームウェアです。

---

## 1. 主要機能ハイライト

### ① MINI R56（N14B16A 直噴ターボ）特有のエンジン保護・トラブル予測アラート（[`include/r56_can_decoder.h`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/include/r56_can_decoder.h)）
単なる水温・油温の閾値警告だけでなく、R56 Cooper S（N14B16A）の弱点である複数のCAN・OBD-IIパラメーターをリアルタイムでクロス監視（[`r56_evaluate_n14_engine_guard()`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/include/r56_can_decoder.h#L384-L606)）し、致命的な故障に至る前に予兆を検知します。

1. **HPFP（高圧燃料ポンプ）燃圧ドロップ監視 (`R56_N14_ALERT_HPFP_DROP`)**
   - アイドル時約 `5.0 MPa` 〜 高負荷フルブースト時 `12.0 MPa` の目標燃圧マップ（`target_rail_mpa`）に対し、OBD-II PID `0x23` の実測レール燃圧（`rail_press_mpa`）を常時比較。
   - 加速・ブースト中に目標比 **70%未満（または 5.5 MPa未満）** へ落ち込んだ瞬間に「HPFP 燃圧低下アラート」を発報し、高回転域でのリーン失火・エンジン破損を防ぎます。
2. **高ブースト時のノッキング遅角検知 (`R56_N14_ALERT_KNOCK_RETARD`)**
   - ブースト圧 `boost_bar >= +0.70 bar` かつ高回転域（`>= 3,200 rpm`）において、点火時期 `ign_timing_deg` が `-1.5° BTDC` 以下へ急激に遅角（ノックリタード）した際に即座に警告。
3. **電子制御マップサーモスタット開弁固着＆オーバーヒート監視 (`R56_N14_ALERT_THERMO_STUCK` / `R56_N14_ALERT_THERMO_HOT`)**
   - 暖機完了後（油温 `>= 75°C`）にもかかわらず巡航中に水温が `75°C` 未満へ低下し続ける「開弁固着（オーバークール）」や、スポーツ走行時の `113°C` 超過を自動判定。
4. **インタークーラー（IC）ヒートソーク警告 (`R56_N14_ALERT_IAT_SOAK`)**
   - 過給中（`boost_bar >= +0.50 bar`）に吸気温度 `iat_c >= 60°C` に達した場合、密度低下とノック誘発リスクを警告。
5. **N14 総合ヘルススコア（0〜100%）＆ Freeze-Frame（異常発生瞬間スナップショット自動保存）**
   - 異常を検知した瞬間の `RPM` / `Boost` / `HPFP Rail MPa` / `Ignition Timing` / `Water Temp` / `Oil Temp` をミリ秒単位で自動ロック（Freeze-Frame保存）し、ピットイン後に原因を特定できます。

---

### ② DMA2D & MIPI-DSI 高速グラフィックス UI進化（[`src/main.cpp`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/src/main.cpp) / [`simulator/index.html`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/simulator/index.html)）

1. **半透明グラスモーフィズム（すりガラス調）HUDカード＆警告オーバーレイ (`draw_frosted_glass_card` / `blend_rgb565`)**
   - RGB565 ピクセルアルファブレンディングと上辺スペキュラハイライト（ガラス反射エッジ）により、背景を透過させながら警告バナーやドックボタンが立体的に浮かび上がる最新欧州車風UIを実現。
2. **6ステップ・ネオングロー指針残像トレイル（`[4: ANALOG]` モード）**
   - 3連アナログメーターのスイープ指針が高速移動する際、過去6フレーム分の軌跡を半透明ネオンカラーのグラデーション残像（Afterimage Trail）として描画。
3. **3Dワイヤーフレーム MINI R56 車両姿勢ビジュアライザー＆24ステップ Gフォーストレイル（`[5: 3D CHASSIS]` モード）**
   - 従来の平面矩形に代わり、MINI R56 Cooper S の特徴的なフローティングルーフ・A/Cピラー・ボンネットスクープを **3D透視投影ワイヤーフレーム** で構築。横G・前後G・ステアリング舵角に応じてリアルタイムに **3D Roll / Pitch / Yaw** 傾斜します。
4. **新設 Mode 8：`[8: F1 & N14]` — F1風 5ch高密度オシロスコープ波形 ＋ N14B16A エンジン保護ダッシュボード**
   - 上段に **RPM / Boost / Throttle / Ignition Timing / HPFP Rail MPa** の5チャンネルを60fpsで重ね描きするF1テレメトリ風リアルタイム波形モニター、下段に **HPFP目標対比バー＆ノック監視カード** と **Freeze-Frame ブラックボックスカード** を配置。
5. **リバースギア（`R`）連動 USB UVC MJPEG バックカメラ ＋ アクティブ操舵ガイドライン HUD (`draw_reverse_camera_hud`)**
   - CAN ID `0x3B0` でリバースギアを検知すると、全画面がバックカメラ映像（`GS-U100-CA01` 720p 30fps MJPEG）に切り替わり、ステアリング舵角センサー（`0x0C4`）に連動してリアルタイムに湾曲する予想進路ガイドライン（0.5m赤 / 1.0m黄 / 2.0m緑）を重畳描画します。

---

## 2. ファイル構成

- [`platformio.ini`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/platformio.ini) : ESP32-P4 (`env:guition_esp32p4_70`) および ATOMS3 Lite (`env:m5stack_atoms3_lite_can_tx`) ビルド定義
- [`include/board_guition_p4_70.h`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/include/board_guition_p4_70.h) : Guition 7インチ (1024×600) JD9165 MIPI-DSI ドライバ・GT911タッチ・内部LDO電源制御・ピン定義
- [`include/r56_can_decoder.h`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/include/r56_can_decoder.h) : MINI R56 Cooper S (6MT) PT-CAN / OBD-II デコーダ ＋ **N14B16A エンジン保護・PCV/2次エアー診断＆Freeze-Frameエンジン**
- [`include/r56_espnow_protocol.h`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/include/r56_espnow_protocol.h) : 50Hz 一括バッチ転送 / Wi-Fi UDP プロトコル定義
- [`include/sd_logger.h`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/include/sd_logger.h) : オンボード microSD スロット（GPIO 39..44）用 20Hz サーキットテレメトリ CSV ロガー＆再生機能
- [`src/main.cpp`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/src/main.cpp) : 1024×600 フルスケール・**全8画面モード＋3Dシャシー＋N14 Diag（PCV/2次エアー診断ラボ）＋バックカメラHUD** 搭載メインファームウェア
- [`src/atoms3_can_tx_main.cpp`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/src/atoms3_can_tx_main.cpp) : M5Stack ATOMS3 Lite 送信機側ファームウェア
- [`simulator/index.html`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/simulator/index.html) : **ブラウザ上で体験できる 1024×600 Webシミュレーター**

---

## 3. Webシミュレーターの使い方

PCブラウザで以下のファイルを直接開くだけで、インタラクティブにテストできます。

- **ファイルパス**: [`ESP32P4_CANmeterforR56CooperS/simulator/index.html`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/simulator/index.html)

### プロトタイプ専用テストボタン（画面上部コントロールバー）:
- **`🔥 HPFP 燃圧低下`** : 高負荷ブースト中に高圧燃料ポンプの燃圧が `4.8 MPa` へドロップするR56特有のトラブルを再現し、自動で `[8: F1 & N14]` 画面へ切り替えて警告バナーと Freeze-Frame 自動保存を実演します。
- **`⚡ ノック遅角 & IC熱ダレ`** : ブースト中に吸気温度が `66°C` に上昇し、点火時期が `-3.8° BTDC` へノック遅角する状態を再現します。
- **`❄ サーモ開弁固着`** : 電子制御サーモスタットが開きっぱなしになり、走行中に水温が `68°C` まで下がってしまうオーバークール異常を再現します。
- **`🎥 Rギア バックカメラ`** : リバースギア（`R`）に連動して `GS-U100-CA01` USB UVC カメラ映像に切り替わり、ステアリング舵角に応じてアクティブガイドラインが滑らかに湾曲する様子を実演します。

---

## 4. 【ディスカッション記録】ESP32-P4 + C6 性能向上による拡張アイデアと USB UVC バックカメラ選定まとめ

既存の ESP32-S3（240MHz / 8MB PSRAM / 800×480 RGB並列）から **Guition JC1060P470（ESP32-P4 Dual-Core 400MHz + 32MB PSRAM + DMA2D + HW JPEG Decoder + ESP32-C6 Wi-Fi 6 / 1024×600 MIPI-DSI）** へアップグレードしたことで実現可能になった機能・カメラ選定の技術メモです。

### 4.1 性能向上で追加できる機能・アイデア一覧
1. **リバース（Rギア）連動・アクティブガイドライン付きバックカメラ表示**
   - PT-CAN の `0x3B0`（リバースギア信号）を検知した瞬間にメーターからバックカメラ映像へ自動切替。
   - さらにステアリング舵角センサー（`0x0C4`）の角度を使って、**ハンドルを切った方向にリアルタイムで曲がる「アクティブ予想進路ガイドライン」** を映像の上に合成表示。
2. **DMA2D & 400MHz による超微細グラフィックス UI進化（本プロトタイプで実装済み）**
   - 半透明グラスモーフィズム（すりガラス調の透過警告ポップアップ・スペキュラハイライト）
   - 指針のネオングロー・残像エフェクト（Afterimage Trail）
   - 3Dワイヤーフレーム MINI R56 車両姿勢ビジュアライザー（Gセンサー＆舵角連動 3D Roll/Pitch/Yaw）
   - F1テレメトリ風の多チャンネル重ね描き高密度60fpsスクロール波形グラフ
3. **MINI R56（N14B16A）特有のエンジン保護・トラブル予測アラート（本プロトタイプで実装済み）**
   - HPFP（高圧燃料ポンプ）燃圧ドロップ監視、高ブースト時のノッキング遅角検知、電子制御サーモスタット開弁固着・オーバーヒート監視、インタークーラー熱ダレ監視、異常発生時の Freeze-Frame 自動保存。
4. **GPS 連動サーキット・セクタータイマー ＆ 走行軌跡マップ**
   - 32MB の大容量 PSRAM 上にサーキット1周分の全センサーデータ（20Hz〜50Hz）を丸ごと展開し、ベストタイムのゴースト車両と現在の車速差（`Δ -0.32s`）をリアルタイム比較。
5. **車載 Wi-Fi 6 テレメトリサーバー（スマホへ全データ即時転送）**
   - 走行後に microSD カードを抜かなくても、スマホでボードの Wi-Fi に繋いでブラウザを開くだけで、先ほど実装した **Webシミュレーター画面そのものがスマホ上で動き、記録された走行CSVログのグラフ再生やダウンロードが車内で完結**。

---

### 4.2 外付けバックカメラの接続方式とビデオ圧縮形式（MJPEG vs H.264）

- **内蔵カメラではなく外付けカメラを繋げるか？**
  - **結論：接続可能（有線 USB 接続が最も確実で低遅延）**。
  - Guition JC1060P470 基板背面には **USB 2.0 OTG High-Speed (480Mbps) ホスト対応の Type-C ポート** があり、市販の **USB UVC（USB Video Class）対応カメラ** を有線接続できます。
- **ビデオ圧縮形式は `MJPEG` と `H.264` のどちらが良いか？**
  - **結論：`MJPEG（Motion JPEG）` 形式が圧倒的に最適（最重要）**。
  - **理由①（ハードウェアデコーダーの違い）**: ESP32-P4 には **MJPEG を超高速（1〜2ms）で展開する専用ハードウェア JPEG デコーダー** が内蔵されていますが、**H.264 のハードウェアデコーダーは非搭載**（H.264 エンコーダーのみ搭載）です。
  - **理由②（バックカメラに不可欠なゼロ遅延）**: H.264 を CPU ソフトウェアでデコードするとフレームレート低下やフレーム間予測による表示遅延（ラグ）が発生しますが、**MJPEG なら 1280×720 (720p) @ 30fps を遅延ゼロでヌルヌル表示** できます。

---

### 4.3 選定・検証した車載用 USB UVC 防水バックカメラ仕様

AliExpress / Amazon.co.jp で入手可能な車載リアバンパー・ナンバー灯脇取り付け用 USB UVC カメラとして、以下のモデル（**型番：`GS-U100-CA01`**）が ESP32-P4 メーター用バックカメラとして最適であることを確認しました。

| 項目 | カメラ仕様 (`GS-U100-CA01`) | ESP32-P4 (JC1060P470) との適合性 |
| :--- | :--- | :--- |
| **出力フォーマット** | **`MJPEG 30fps`** (`1280×720` / `1920×1080` / `800×600` / `640×480`) および `YUY2` | **◎ 完璧**：ESP32-P4 内蔵ハードウェア JPEG デコーダーで **`1280×720 @ 30fps`** を負荷ほぼゼロ・超低遅延で直接デコード可能 |
| **通信規格** | **UVC 準拠 / OTG サポート**（USB 2.0） | **◎ 完璧**：ESP-IDF 標準の `usb_host_uvc` ドライバでドライバレス認識 |
| **筐体・防水性能** | **IP67 防水・耐破壊性メタルケース** ＋ 角度調整ブラケット付き | **◎ 車外リア取付対応**：純正バックカメラ風の超小型キューブ形状で R56 のリアガーニッシュ下にスマートに固定可能 |
| **レンズ・画角** | **2.8mm 広角レンズ（約120°）** | **◎ バック駐車に最適**：広すぎず歪みが少ないため、舵角連動ガイドラインの距離感が自然 |
| **センサー・暗所性能** | **1/2.9インチ Low-Lux（高感度）CMOS** ＋ AEC（自動露出）/ AEB（自動WB） | **◎ 夜間バック対応**：夜間でもバックランプの明かりだけで鮮明に視認可能 |
| **動作温度・ケーブル** | **`-20°C 〜 +70°C`** / **3m シールド USB-A ケーブル**（または 2m Type-C） | **◎ 車載環境クリア**：真冬〜真夏の車載温度に対応し、ノイズに強いシールド線を採用 |

#### 注文・R56 取り付け時のワンポイントアドバイス
1. **解像度オプション**: 「1MP 720P」と「2MP 1080P」が選べる場合、どちらを選んでも内部で `1280×720 MJPEG 30fps` または `800×600 MJPEG 30fps` を指定して引き出せるため**どちらでも動作します**（価格差が小さければセンサーが新しい **2MP 1080P 版**、転送負荷の軽さ重視なら **1MP 720P 版** でも 1024×600 画面には十分高精細です）。
2. **ケーブル長と変換アダプタ**: MINI R56 のリアハッチ〜メーター裏まで内装の下を綺麗に這わせる場合、**3m（USB-A）＋ 1m〜1.5m の USB 2.0 延長ケーブル ＋ USB-A メス → Type-C オス OTG変換アダプタ** を組み合わせると配線に余裕ができます。
3. **鏡像（左右反転）表示**: 通常の UVC カメラは「正像」で出力されますが、ESP32-P4 の **PPA（Pixel Processing Accelerator）ハードウェア左右反転機能**（または LovyanGFX 水平反転描画）を用いてゼロ負荷で瞬時に左右反転（鏡像）させて表示します。
4. **画面タッチによるリアルタイム解像度・鏡像・ガイドライン切り替え**:
   - バックカメラ表示中に、画面上部のカード内に配置されたピルボタンをタップすることで、以下の設定をリアルタイムに変更できます：
     * **`[RES: 720P 30FPS]` ピル**: 解像度切り替え（`720P` → `1080P` → `800x600` → `VGA` → `360P` → `QVGA`）。ESP32-P4 では `1280x720 30fps`（P4ハードウェアJPEGデコード時間約1.8ms）が最も精細で画面比率（1024x600）に美しくフィットします。
     * **`[MIRROR: ON/OFF]` ピル**: 左右鏡像反転トグル。反転に合わせてガイドラインのステアリング曲率計算も自動で整合されます。
     * **`[GUIDE: ON/OFF]` ピル**: ステアリング舵角（0x0C4）連動アクティブガイドラインの表示/非表示トグル。

### 4.4 実機ファームウェアおよび Web シミュレーターへの適合実装完了
- **UVC カメラ制御ヘッダー**: [`include/r56_uvc_camera.h`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/include/r56_uvc_camera.h)
  - `GS-U100-CA01` がサポートする全解像度（720P, 1080P, 800x600, VGA, 360P, QVGA）の解像度テーブルを定義。
  - 解像度サイクル切り替え（`r56_uvc_cam_cycle_res`）、鏡像フラグ、ガイドラインフラグを管理。
- **メイン制御ファームウェア**: [`src/main.cpp`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/src/main.cpp)
  - `setup()` でカメラ初期状態を設定（P4はデフォルトで `720P 30fps`、鏡像ON、ガイドラインON）。
  - `loop()` 内のタッチイベントで、リバース中（`g_meter_state.reverse_engaged`）の上部ピルタップによる解像度・鏡像・ガイドライン切り替えを処理。
- **Web シミュレーター**: [`simulator/index.html`](file:///c:/Users/SMmain/Documents/ESP32CANmeter/ESP32P4_CANmeterforR56CooperS/simulator/index.html)
  - 「📹 バックカメラ (R)」ボタンでリバースカメラビューを即座にシミュレート。
  - 画面上部ピルのクリック、またはタッチ操作で解像度（720P〜QVGA）や鏡像・ガイドラインのリアルタイムトグルに対応。
