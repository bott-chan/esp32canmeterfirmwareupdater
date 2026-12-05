# ESP32 CAN Meter Project

ESP32-S3（4.3インチ 800×480）および ESP32-P4（7.0インチ 1024×600）を用いた車載CANメーター＆テレメトリプロジェクトです。

## Webアップデーター（開発環境不要・Chrome / Edge 対応）

[`docs/index.html`](docs/index.html) に **ESP Web Tools** ベースの Web Flasher を同梱しています。
GitHub Pages（`Settings` → `Pages` → Branch: `main` / Folder: `/docs`）を有効にすることで、PlatformIO や VSCode を入れていないPCからでも USB-C 接続＋ブラウザ操作だけで最新ファームウェアを書き込めます。

- **対応ビルド（Waveshare ESP32-S3-Touch-LCD-4.3B）**:
  - **GR Copen** (`CANmeterforGRCopen` v2.0.0)
  - **Mazda RX-8** (`CANmeterforRX8` v2.0.1)
  - **汎用テンプレート** (`CANmeterTemplate` v2.0.0)
- **NVS設定保持**: アプリ領域・ブート領域の4分割書き込み（`0x9000–0xDFFF` の NVS を上書きしない構成）のため、カスタム項目選択・起動時タブ・言語設定を引き継いだままアップデートできます。
- **バイナリ更新手順**: 各プロジェクトで `pio run` 後、`.\docs\update_binaries.ps1` を実行して `git commit` & `git push` します。

## プロジェクト構成

- **[`CANmeterforGRCopen/`](CANmeterforGRCopen/README.md)** : **Toyota / Daihatsu GR Copen（LA400A / LA400K 5MT / KF-VET）専用 Waveshare ESP32-S3 4.3インチ (800×480) CANメーター v2.0**
  - 全8タブ（`R35 GR` / `STREET 1` / `STREET 2` / `CIRCUIT` Defi DSDF風 / `SPORT` / `ANALOG` / `CHASSIS` / `CAN`）、ゼロフリッカー描画、イルミ連動減光、日本語/英語切替、NVS設定保存対応
  - PCブラウザで試せる [`CANmeterforGRCopen/ESP32CANmeter/simulator/index.html`](CANmeterforGRCopen/ESP32CANmeter/simulator/index.html) 同梱
- **[`CANmeterforRX8/`](CANmeterforRX8/)** : **Mazda RX-8（SE3P 6MT / 13B-MSP）専用 Waveshare ESP32-S3 4.3インチ CANメーター v2.0.1**
  - 9,000 RPM スケール・負圧計・RX-8エンブレムロゴ入りの全8タブ構成、イルミ連動減光、日本語/英語切替、NVS設定保存対応
- **[`CANmeterTemplate/`](CANmeterTemplate/README.md)** : **他車種移植用 汎用テンプレート（Waveshare ESP32-S3 4.3インチ v2.0）**
  - `vehicle_config.h` 集約設定＋標準 ISO 15765-4 OBD-II デコーダをベースにした移植用テンプレート
- **[`ESP32P4_CANmeterforR56CooperS/`](ESP32P4_CANmeterforR56CooperS/README.md)** : **MINI R56 Cooper S（2007 6MT / N14B16A）専用 7.0インチ (1024×600) ESP32-P4 + ESP32-C6 正式版 CANメーター＆ロガー**
  - Guition JC1060P470（ESP32-P4 + ESP32-C6 / 1024×600 IPS MIPI-DSI / PPA DMA2D高速描画・ゼロコピーダブルバッファ）対応メインファームウェア
  - M5Stack ATOMS3 Lite + Mini CAN Unit からの 50Hz Wi-Fi UDP ワイヤレスCANブリッジ対応
  - PCブラウザで試せる [`ESP32P4_CANmeterforR56CooperS/simulator/index.html`](ESP32P4_CANmeterforR56CooperS/simulator/index.html) 同梱
- **`archive/ESP32CANmeterforR56CooperS/`** : **【アーカイブ】MINI R56 Cooper S 専用 Waveshare ESP32-S3 4.3インチ (800×480) 旧版**

詳細は各サブディレクトリの `README.md` をご参照ください。
