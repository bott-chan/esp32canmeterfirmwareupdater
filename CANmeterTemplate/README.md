# ESP32-S3 OBD-II / CAN メーター テンプレート

Waveshare **ESP32-S3-Touch-LCD-4.3B**（800×480 RGB IPS タッチ液晶・内蔵 TJA1051 CAN トランシーバ）向けの **ゼロ・フリッカー 8画面 OBD-II/CAN メーターテンプレート** です。

別車種へ移植したい場合は、このフォルダ（`CANmeterTemplate`）ごとコピーして車両名フォルダへリネームし、2つのヘッダファイルを調整するだけで流用できます。

---

## 含まれる機能（v2.0 ベース）

- **全8タブ構成**
  1. `[1: R35]` : R35 GT-R 風 5連アナログクラスター（起動デフォルト / ピーク無しの滑らか針補間）
  2. `[2: STREET 1]` : Defi 風 リボンタコメーター＋4項目＋下部選択スロット
  3. `[3: STREET 2]` : Defi 風 3列デジタルグリッド＋下部選択スロット
  4. `[4: CIRCUIT]` : Defi 風 デュアルリングタコメーター（外側×1000 / 内側×100 RPM）＋斜めスピード枠＋下部選択スロット
  5. `[5: SPORT]` : 2×3 センサーカード＋リアルタイムトレンドグラフ（全枠選択可）
  6. `[6: ANALOG]` : 3連円形アナログ＋7セグLED＋下部4カード（上3連選択可）
  7. `[7: CHASSIS]` : 4輪車速＋舵角＋前後左右Gサークル＋軌跡
  8. `[8: CAN]` : 生 CAN ID / データ HEX モニタ（車両解析用）
- **ゼロ・フリッカー描画最適化**: `12.5MHz` PCLK + 20ラインバウンスバッファ + 内部SRAM文字描画 + ダブルバッファ独立キャッシュ
- **下部3ボタン操作**: タブ切替 / ピークリセット / 日本語⇔English リアルタイム切替
- **NVS 設定記憶**: タッチ選択した全カスタムスロット・言語設定・最終タブを本体フラッシュに自動保存

---

## 他車種へ移植する手順

1. **フォルダをコピー**: `CANmeterTemplate` を新しい車種名（例：`CANmeterforGR86`）でコピーします。
2. **`include/vehicle_config.h` を編集**:
   - `VEHICLE_NAME_HEADER`（車名）/ `VEHICLE_NVS_NAMESPACE`（NVS名）
   - `VEHICLE_IS_TURBO`（ターボ `1` / NA `0`）
   - `VEHICLE_MAX_RPM` / `VEHICLE_REDLINE_RPM` / `VEHICLE_SPEED_MAX_KMH`
   - 警告しきい値・デフォルト表示スロット
3. **`include/vehicle_can_decoder.h` を拡張**:
   - 標準 OBD-II Mode 01（500kbps）の取得はそのまま動作します。
   - `[8: CAN]` タブで実車の CAN フレームを観察し、車速・回転数・4輪速・Gセンサー・舵角などの固有 CAN ID を `vehicle_decode_can_frame()` 内の `switch (can_id)` に追加してください。
4. **ビルド・書き込み**:
   ```bash
   pio run -e waveshare_esp32s3_43b -t upload
   ```
