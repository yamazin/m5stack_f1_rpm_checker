/*
 * M5Stack Speedometer with Hall Sensor (M5Unified 版 / 高速回転対応)
 * -----------------------------------------------------------------
 * タイヤに取り付けた磁石をホールセンサで検知し、速度(km/h)と回転数(RPM)を表示します。
 *
 * 改善点 (高速回転対応):
 *   1. 時間計測を millis() → micros() に変更 (1µs 解像度で 6000+ RPM でも高精度)
 *   2. ADC サンプリングを FreeRTOS の独立タスクとして Core 0 にピン留め
 *      (Core 1 の表示更新と並列実行 → パルス取りこぼし防止)
 *   3. 直近 8 パルス分の移動平均で RPM を算出 (ノイズ低減 / 滑らかな表示)
 *   4. デジタルホールセンサ使用時はハードウェア割り込み (FALLING) で検知
 *
 * Library:
 *   - M5Unified  (m5stack/M5Unified)
 *
 * Hardware:
 *   - M5Stack Basic / Core
 *   - アナログ出力ホールセンサ (例: SS49E, A1324) または
 *     デジタル出力ラッチ型 (例: A3144) ※高速回転は後者を推奨
 *
 * Wiring (M5Stack Basic, Port B - Grove):
 *   ホールセンサ VCC  → 3.3V (または 5V)
 *   ホールセンサ GND  → GND
 *   ホールセンサ OUT  → G36 (ADC1_CH0 / 入力専用)
 *
 *   ※デジタルセンサに変更する場合は DIGITAL_HALL_SENSOR を true にする。
 *     A3144 は外部 10kΩ プルアップ抵抗が必要 (コードでは INPUT_PULLUP も併用)。
 *
 * ★ ビルドサイズについて ★
 *   日本語フォント (lgfxJapanGothic 複数サイズ) を使用するため、
 *   標準パーティションでは flash 容量を超えます。以下を設定してください。
 *
 *   [Arduino IDE]
 *     ツール → パーティションスキーム → "Huge APP (3MB No OTA / 1MB SPIFFS)"
 *
 *   [PlatformIO]
 *     platformio.ini に  board_build.partitions = huge_app.csv  を追記済み
 */

#include <M5Unified.h>

// =========================================================
//  Configuration
// =========================================================
// ピン: 推奨は G26 (Port B Grove・黄色線、内部プルアップ可)
//       G36 (Port B Grove・白線、入力専用) でも動作します
static const int    HALL_PIN              = 26;
static const bool   DIGITAL_HALL_SENSOR   = true;     // デジタル出力なので true

// デジタルセンサの極性 (true: アクティブ Low, false: アクティブ High)
//   - A3144 / 多くのモジュール: 磁石接近で LOW → true
//   - 一部のモジュール: 磁石接近で HIGH → false
static const bool   HALL_ACTIVE_LOW       = true;

// 内部プルアップ/ダウンを有効にするか
//   - センサモジュールに既にプルアップが載っているなら false で OK
//   - 不明 / 必要なら true (G36 ではプルアップ不可なので外部 10kΩ を用意)
static const bool   HALL_USE_INTERNAL_PULL = true;

// タイヤ仕様
static const float  TIRE_DIAMETER_MM      = 57.2f;
static const int    MAGNETS_PER_ROTATION  = 2;

// アナログ閾値 (DIGITAL_HALL_SENSOR = false の時のみ使用)
static const int    ADC_THRESHOLD_HIGH    = 2800;
static const int    ADC_THRESHOLD_LOW     = 2400;

// PULSE_HISTORY_SIZE: ISR が書き込むリングバッファのサイズ
// 現在の安定計測モードでは未使用 (デバッグ/将来の拡張用に残置)
static const int    PULSE_HISTORY_SIZE    = 6;

// === 安定計測モード設定 (パルス計数法) ===
// 一定時間内のパルス数を集計して平均速度を計算する方式。
// 多数のパルスを統計的に集計するため、振動由来の偽パルスが
// 数個混じっても誤差はわずかになり、値が非常に安定します。

// 測定 & 表示更新ウィンドウ [ms]
//   この時間内に検出したパルス数から速度を計算します。
//   - 大きくするほど安定 (推奨: 500 - 2000)
//   - 小さくするほど反応速い (低速時に値が揺れやすい)
static const unsigned long MEASURE_WINDOW_MS = 500;

// 出力 EMA フィルタ係数 (0.0 - 1.0)
//   1.0 = フィルタ無効 / 0.6 = ほどほど / 0.3 = 強くスムージング
static const float OUTPUT_SMOOTHING       = 0.6f;

// 異常値検出: 直前値と比べてこの比率を超える急変は無視
//   - 2.0 = 倍以上の急変動は無視 (推奨)
static const float ANOMALY_RATIO          = 2.0f;
// この速度未満では異常値チェックを発動しない [km/h]
// (低速域では比率比較が無意味なため)
static const float ANOMALY_MIN_KMH        = 5.0f;
// 連続でこの回数異常値を弾いたら、諦めて新値を採用
// (実際に大きく速度が変わった場合に固まらないように)
static const int   ANOMALY_BREAK_COUNT    = 3;

// === アダプティブデバウンス ===
// バウンス時間は速度依存 (低速ほど長い)。固定値では低速時に効かないため、
// 直近の平均パルス間隔 × ADAPT_RATIO_NUM/DEN をデバウンス時間とする。
//
//   debounce = avgInterval × 4 / 10  (= 40%)
//
// 低速時:  間隔 17ms → デバウンス 6.8ms (2ms バウンスを除去)
// 高速時:  間隔  4ms → デバウンス 1.6ms (4ms 実パルス通過)
static const unsigned long ADAPT_RATIO_NUM     = 4;   // ratio = NUM/DEN
static const unsigned long ADAPT_RATIO_DEN     = 10;
// デバウンスの下限 / 上限 [µs]
//   - MIN: 80 km/h (4ms間隔) を取りこぼさないよう 600 程度
//   - MAX: 極低速時の暴走防止 50ms 程度
static const unsigned long DEBOUNCE_MIN_US     = 600;
static const unsigned long DEBOUNCE_MAX_US     = 50000;
// この時間以上パルスが無ければ「再始動」とみなして履歴をリセット [µs]
static const unsigned long LONG_PAUSE_US       = 1000000;  // 1秒

// 停止判定タイムアウト [ms]
//   この時間パルスが来なければ 0 km/h と表示
static const unsigned long STOP_TIMEOUT_MS = 1500;

// 画面更新間隔 (測定ウィンドウと同じにします)
static const unsigned long DISPLAY_INTERVAL_MS = MEASURE_WINDOW_MS;

// =========================================================
//  Globals (volatile: ISR / 別タスクからアクセス)
// =========================================================
volatile unsigned long pulseTimestamps[PULSE_HISTORY_SIZE];
volatile int           pulseHead       = 0;
volatile int           validPulses     = 0;
volatile unsigned long pulseCount      = 0;
volatile int           latestAdc       = 0;
volatile bool          magnetPresent   = false;
volatile unsigned long avgIntervalUs   = 0;  // アダプティブデバウンス用

float                  tireCircumMm    = 0.0f;
float                  speedKmhSmooth  = 0.0f;
float                  maxSpeedKmh     = 0.0f;
float                  maxRpm          = 0.0f;

// クリティカルセクション
portMUX_TYPE pulseMux = portMUX_INITIALIZER_UNLOCKED;

// =========================================================
//  Pulse Recording
//   - ISR 経路:  IRAM_ATTR、同一コアなので spinlock 不要 (軽量)
//   - Task 経路: Core0 から呼ばれる → spinlock で main loop と同期
// =========================================================

// デジタルホールセンサ用 ISR (FALLING エッジ)
//   ※ inline / portENTER_CRITICAL_ISR を使うと
//     "dangerous relocation: l32r" リンカエラーが出るため、
//     ISR 内部で直接処理する。
volatile unsigned long lastPulseMicros = 0;

void IRAM_ATTR onHallInterrupt() {
  unsigned long t = micros();
  unsigned long delta = (unsigned long)(t - lastPulseMicros);

  // 長時間のパルス無し → 再始動扱いにして履歴をリセット
  //   (停止 → 急再開時に古い avgInterval が悪さしないように)
  if (delta > LONG_PAUSE_US) {
    avgIntervalUs = 0;
    lastPulseMicros = t;
    return;  // 1発目はタイムスタンプ更新のみで、カウントは次回から
  }

  // アダプティブデバウンス時間を計算
  //   平均間隔の 40% をデバウンスに使う (バウンスは間隔より十分短い前提)
  unsigned long debounce;
  if (avgIntervalUs == 0) {
    debounce = DEBOUNCE_MIN_US;
  } else {
    debounce = avgIntervalUs * ADAPT_RATIO_NUM / ADAPT_RATIO_DEN;
    if (debounce < DEBOUNCE_MIN_US) debounce = DEBOUNCE_MIN_US;
    if (debounce > DEBOUNCE_MAX_US) debounce = DEBOUNCE_MAX_US;
  }

  // バウンス除去
  if (delta < debounce) {
    return;
  }

  // 平均間隔を更新 (簡易 EMA: 50/50)
  if (avgIntervalUs == 0) {
    avgIntervalUs = delta;
  } else {
    avgIntervalUs = (avgIntervalUs + delta) / 2;
  }

  lastPulseMicros = t;

  int newHead = (pulseHead + 1) % PULSE_HISTORY_SIZE;
  pulseTimestamps[newHead] = t;
  pulseHead = newHead;
  if (validPulses < PULSE_HISTORY_SIZE) validPulses++;
  pulseCount++;
}

// アナログサンプリングタスク (Core 0) から呼ぶパルス記録関数
void recordPulseFromTask() {
  portENTER_CRITICAL(&pulseMux);
  unsigned long t = micros();
  int newHead = (pulseHead + 1) % PULSE_HISTORY_SIZE;
  pulseTimestamps[newHead] = t;
  pulseHead = newHead;
  if (validPulses < PULSE_HISTORY_SIZE) validPulses++;
  pulseCount++;
  portEXIT_CRITICAL(&pulseMux);
}

// =========================================================
//  Hall Sensor Sampling Task (Core 0 ピン留め / アナログ用)
// =========================================================
void hallSensorTask(void* parameter) {
  unsigned long lastYield = micros();
  for (;;) {
    int adc = analogRead(HALL_PIN);
    latestAdc = adc;

    // ヒステリシス付きエッジ検出
    if (!magnetPresent && adc > ADC_THRESHOLD_HIGH) {
      magnetPresent = true;
      recordPulseFromTask();
    } else if (magnetPresent && adc < ADC_THRESHOLD_LOW) {
      magnetPresent = false;
    }

    // 5ms ごとに FreeRTOS へ譲って WDT を回避
    unsigned long now = micros();
    if (now - lastYield > 5000) {
      lastYield = now;
      vTaskDelay(1);
    }
  }
}

// =========================================================
//  RPM / Speed 計算 (パルス計数法 / 安定計測モード)
//   - 直近のパルス数を一定時間で割って平均速度を求める方式
//   - 多数のパルスを集計するため統計的にノイズに強い
//   - 急激な変化には追従しないが、値が非常に安定する
// =========================================================
void calculateSpeed(float &rpm, float &speedKmh) {
  static unsigned long lastSampleMicros = 0;
  static unsigned long lastSampleCount  = 0;
  static unsigned long lastPulseSeenMicros = 0;
  static bool          initialized      = false;

  unsigned long now;
  unsigned long currentCount;
  unsigned long currentLastPulse;

  // ISR / 別タスクと共有する変数を安全にスナップショット
  portENTER_CRITICAL(&pulseMux);
  currentCount     = pulseCount;
  currentLastPulse = lastPulseMicros;
  portEXIT_CRITICAL(&pulseMux);
  now = micros();

  if (!initialized) {
    lastSampleMicros = now;
    lastSampleCount = currentCount;
    lastPulseSeenMicros = currentLastPulse;
    initialized = true;
    rpm = 0.0f;
    speedKmh = 0.0f;
    return;
  }

  unsigned long deltaMicros = now - lastSampleMicros;
  unsigned long deltaCount  = currentCount - lastSampleCount;

  // 次回ウィンドウの基準を更新
  lastSampleMicros = now;
  lastSampleCount  = currentCount;

  // 停止判定: 最終パルスから一定時間経過していれば 0
  unsigned long sinceLastPulseMs = (now - currentLastPulse) / 1000UL;
  if (sinceLastPulseMs > STOP_TIMEOUT_MS || deltaCount == 0) {
    rpm = 0.0f;
    speedKmh = 0.0f;
    return;
  }

  if (deltaMicros == 0) {
    rpm = 0.0f;
    speedKmh = 0.0f;
    return;
  }

  // pulses/sec = deltaCount / (deltaMicros × 1e-6)
  float pulsesPerSec = (float)deltaCount * 1000000.0f / (float)deltaMicros;
  rpm = pulsesPerSec * 60.0f / (float)MAGNETS_PER_ROTATION;
  speedKmh = rpm * tireCircumMm * 60.0f / 1000000.0f;
}

// =========================================================
//  Display (Portrait 240 x 320)
//   ┌──────────────────────┐  0
//   │   Speedometer        │  Title bar (28)
//   ├──────────────────────┤
//   │  RPM                 │
//   │   12345              │  Large RPM (yellow / white)
//   │                      │
//   ├──────────────────────┤
//   │  Max: 12345 RPM      │  Small max (orange)
//   ├──────────────────────┤
//   │  Speed               │
//   │   80.5  km/h         │  Large speed (cyan / white)
//   │                      │
//   ├──────────────────────┤
//   │ Pulses: 1234         │  Debug (small)
//   │ [A]Reset [B]Redraw   │
//   └──────────────────────┘  320
// =========================================================
// =========================================================
//  Opening Screen ("MORO II" タイトル, 2秒間)
//   フラッシュ容量節約のため、日本語フォントは lgfxJapanGothic_16
//   1種類のみ使用し、setTextSize() で拡大している。
// =========================================================
void drawOpening() {
  M5.Display.fillScreen(BLACK);
  M5.Display.setTextColor(RED, BLACK);
  M5.Display.setTextDatum(middle_center);

  // "MORO II" - 一番大きく (ASCII のみなのでデフォルトフォントを 5倍)
  M5.Display.setFont(&fonts::Font0);
  M5.Display.setTextSize(5);
  M5.Display.drawString("MORO II", 120, 60);

  // 日本語フォントに切り替え (以降全て同じフォント)
  M5.Display.setFont(&fonts::lgfxJapanGothic_16);

  // "モロ・ダッシュ" - 2倍スケール (= 32px相当)
  M5.Display.setTextSize(2);
  M5.Display.drawString("モロ・ダッシュ", 120, 150);

  // "〜さらば" / "　　愛しき人よ〜" - 同じく 2倍スケール
  M5.Display.drawString("〜さらば", 120, 215);
  M5.Display.drawString("　　愛しき人よ〜", 120, 255);

  delay(4000);

  // フォント / スケール / 描画基準点をデフォルトに戻す
  M5.Display.setFont(&fonts::Font0);
  M5.Display.setTextSize(1);
  M5.Display.setTextDatum(top_left);
}

void drawStatic() {
  M5.Display.fillScreen(BLACK);

  // Title bar - 赤背景 + 日本語タイトル (lgfxJapanGothic_16 等倍)
  M5.Display.fillRect(0, 0, 240, 28, RED);
  M5.Display.setTextColor(WHITE, RED);
  M5.Display.setFont(&fonts::lgfxJapanGothic_16);
  M5.Display.setTextSize(1);
  M5.Display.setTextDatum(middle_center);
  M5.Display.drawString("MORO  II  最速伝説", 120, 14);

  // 以降の表示はデフォルトフォント / top_left 基準に戻す
  M5.Display.setFont(&fonts::Font0);
  M5.Display.setTextDatum(top_left);
  M5.Display.setTextSize(1);

  // ボタン説明 (画面最下部)
  M5.Display.setTextColor(DARKGREY, BLACK);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(10, 308);
  M5.Display.print("[A]Reset  [B]Redraw");
}

void updateDisplay(float rpm) {
  // ============ RPM (Large) ============
  // y: 35 - 135
  M5.Display.fillRect(0, 35, 240, 100, BLACK);

  M5.Display.setTextColor(YELLOW, BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(10, 40);
  M5.Display.print("RPM");

  M5.Display.setTextColor(WHITE, BLACK);
  M5.Display.setTextSize(6);
  M5.Display.setCursor(15, 70);
  M5.Display.printf("%5.0f", rpm);

  // ============ Max RPM (Small) ============
  // y: 140 - 165
  M5.Display.fillRect(0, 140, 240, 25, BLACK);
  M5.Display.setTextColor(ORANGE, BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(10, 145);
  M5.Display.printf("Max: %5.0f RPM", maxRpm);

  // ============ Speed (Large) ============
  // y: 170 - 280
  M5.Display.fillRect(0, 170, 240, 110, BLACK);

  M5.Display.setTextColor(CYAN, BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(10, 175);
  M5.Display.print("Speed");

  M5.Display.setTextColor(WHITE, BLACK);
  M5.Display.setTextSize(6);
  M5.Display.setCursor(15, 205);
  M5.Display.printf("%5.1f", speedKmhSmooth);

  M5.Display.setTextColor(LIGHTGREY, BLACK);
  M5.Display.setTextSize(2);
  M5.Display.setCursor(170, 257);
  M5.Display.print("km/h");

  // ============ Debug ============
  M5.Display.fillRect(0, 287, 240, 16, BLACK);
  M5.Display.setTextColor(DARKGREY, BLACK);
  M5.Display.setTextSize(1);
  M5.Display.setCursor(10, 290);
  if (DIGITAL_HALL_SENSOR) {
    int level = digitalRead(HALL_PIN);
    M5.Display.printf("Pin:%d  Pulses:%lu", level, (unsigned long)pulseCount);
    Serial.printf("PIN:%d\tRPM:%.1f\tSpeed:%.2f\n",
                  level, rpm, speedKmhSmooth);
  } else {
    M5.Display.printf("ADC:%d Pulses:%lu", latestAdc, (unsigned long)pulseCount);
    Serial.printf("ADC:%d\tRPM:%.1f\tSpeed:%.2f\n",
                  latestAdc, rpm, speedKmhSmooth);
  }
}

void resetStats() {
  maxSpeedKmh = 0.0f;
  maxRpm = 0.0f;
  portENTER_CRITICAL(&pulseMux);
  pulseCount = 0;
  validPulses = 0;
  portEXIT_CRITICAL(&pulseMux);
  drawStatic();
}

// =========================================================
//  Setup
// =========================================================
void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  Serial.begin(115200);

  // 画面を縦向き (Portrait, 240 x 320) に設定
  //   0: USB が右に来る向き
  //   2: 上下反転 (USB が左に来る向き)
  M5.Display.setRotation(2);

  // オープニング画面 (2秒)
  drawOpening();

  tireCircumMm = PI * TIRE_DIAMETER_MM;

  if (DIGITAL_HALL_SENSOR) {
    // 入力モード設定
    if (HALL_USE_INTERNAL_PULL) {
      pinMode(HALL_PIN, HALL_ACTIVE_LOW ? INPUT_PULLUP : INPUT_PULLDOWN);
    } else {
      pinMode(HALL_PIN, INPUT);
    }
    // 磁石接近側のエッジで割り込み
    attachInterrupt(digitalPinToInterrupt(HALL_PIN),
                    onHallInterrupt,
                    HALL_ACTIVE_LOW ? FALLING : RISING);
    Serial.printf("Mode: DIGITAL hall sensor (GPIO%d, %s edge)\n",
                  HALL_PIN, HALL_ACTIVE_LOW ? "FALLING" : "RISING");
  } else {
    pinMode(HALL_PIN, INPUT);
    analogReadResolution(12);
    // Core 0 でホール検出タスクを実行 (Core 1 は表示専用)
    xTaskCreatePinnedToCore(
        hallSensorTask,   // 関数
        "hallTask",       // 名称
        4096,             // スタック
        NULL,             // 引数
        2,                // 優先度
        NULL,             // ハンドル
        0                 // Core 0 にピン留め
    );
    Serial.println(F("Mode: ANALOG hall sensor (Core0 sampling)"));
  }

  drawStatic();
  Serial.printf("Tire circumference: %.2f mm\n", tireCircumMm);
}

// =========================================================
//  Main Loop (Core 1: 表示専用)
// =========================================================
void loop() {
  M5.update();

  if (M5.BtnA.wasPressed()) resetStats();
  if (M5.BtnB.wasPressed()) drawStatic();

  static unsigned long lastDisplay = 0;
  unsigned long now = millis();
  if (now - lastDisplay >= DISPLAY_INTERVAL_MS) {
    lastDisplay = now;

    float rpm, speedKmh;
    calculateSpeed(rpm, speedKmh);

    // 異常値検出: 直前値と比べて大きく違う場合は採用しない
    static float lastAcceptedSpeed = 0.0f;
    static float lastAcceptedRpm   = 0.0f;
    static int   anomalyStreak     = 0;
    bool isAnomaly = false;

    if (speedKmh >= ANOMALY_MIN_KMH && lastAcceptedSpeed >= ANOMALY_MIN_KMH) {
      float ratio = speedKmh / lastAcceptedSpeed;
      if (ratio > ANOMALY_RATIO || ratio < (1.0f / ANOMALY_RATIO)) {
        isAnomaly = true;
      }
    }

    if (isAnomaly && anomalyStreak < ANOMALY_BREAK_COUNT) {
      // 異常値として無視 → 直前値を維持
      anomalyStreak++;
      speedKmh = lastAcceptedSpeed;
      rpm      = lastAcceptedRpm;
    } else {
      // 採用
      anomalyStreak = 0;
      lastAcceptedSpeed = speedKmh;
      lastAcceptedRpm   = rpm;
    }

    // EMA スムージング (OUTPUT_SMOOTHING で調整)
    speedKmhSmooth = speedKmhSmooth * (1.0f - OUTPUT_SMOOTHING)
                   + speedKmh * OUTPUT_SMOOTHING;
    if (speedKmhSmooth > maxSpeedKmh) maxSpeedKmh = speedKmhSmooth;
    if (rpm > maxRpm) maxRpm = rpm;

    updateDisplay(rpm);
  }

  delay(2);  // CPU を解放
}
