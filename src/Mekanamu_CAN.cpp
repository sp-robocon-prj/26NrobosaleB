// mecanum_can_control_serial_debug.ino
#include <Arduino.h>
#include <Ticker.h>
#include <stdio.h>
#include <esp_timer.h> // 追加：実時間計測用
#include <math.h>      // 追加：浮動小数の丸め処理（round）用

//------------------------------------------------------
// CAN通信関連設定

#include "driver/twai.h"  // CANライブラリ

// CANピン設定
#define TWAI_TX_PIN GPIO_NUM_5
#define TWAI_RX_PIN GPIO_NUM_4
const int STBY = 21;  // 6

// CAN_ID(0~2047の範囲で入力 IDは小さいほど優先度が高くなる)
int CAN_ID = 300;  // 0x???(16進数)

// CAN受信タスクのハンドル
TaskHandle_t twai_rx_task_handle = NULL;

// CAN受信メッセージ格納部分(int64_t型)
volatile int64_t msgStr;
int64_t candata;  // 保持データ
static portMUX_TYPE can_data_mux = portMUX_INITIALIZER_UNLOCKED;

// TWAI を初期化する関数（再利用用）
bool twai_init() {
  twai_general_config_t g_config =
    TWAI_GENERAL_CONFIG_DEFAULT(TWAI_TX_PIN, TWAI_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    Serial.println("Driver install failed");
    return false;
  }

  if (twai_start() != ESP_OK) {
    Serial.println("TWAI start failed");
    twai_driver_uninstall();
    return false;
  }

  Serial.println("TWAI started");
  return true;
}

// ===============================
// 受信コールバック風タスク
// ===============================
void twai_receive_task(void *arg) {
  twai_message_t rx_msg;

  while (1) {
    // バス状態チェック
    twai_status_info_t st;
    twai_get_status_info(&st);

    if (st.state == TWAI_STATE_BUS_OFF) {
      Serial.println("[ERROR] BUS OFF detected → Re-init driver...");

      // 一旦止めて入れ直す
      twai_stop();
      twai_driver_uninstall();

      if (!twai_init()) {
        Serial.println("[FATAL] TWAI re-init failed");
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }

      Serial.println("[INFO] TWAI re-initialized");
      continue;
    }

    // 通常受信
    if (twai_receive(&rx_msg, pdMS_TO_TICKS(1000)) == ESP_OK) {
      taskENTER_CRITICAL(&can_data_mux);
      memcpy((void *)&msgStr, rx_msg.data, 8);
      taskEXIT_CRITICAL(&can_data_mux);
    } else {
      taskENTER_CRITICAL(&can_data_mux);
      msgStr = -1;
      taskEXIT_CRITICAL(&can_data_mux);
    }
  }
}

//---------------------------------------------------------
// メカナムホイール関連設定

int max_m;
int mathM[4];            //  M1/  \M2
int pwmM[4];             //  M3\  /M4  モータ配置
const uint8_t M1a = 6;   // 6
const uint8_t M2a = 10;  // 10
const uint8_t M3a = 3;   // 3
const uint8_t M4a = 1;   // 1
const uint8_t M1b = 8;   // 8
const uint8_t M2b = 20;  // 20
const uint8_t M3b = 2;   // 2
const uint8_t M4b = 0;   // 0

// PWM周波数
int Hz = 800;  // PWM周波数

int X = 127, Y = 127, R = 127;  // アナログスティック  （前後：X 横：Y 回転：R  ）
int X1, Y1, R1, S1;              // マッピング後のX,Y,Z,Sデータ
uint8_t XnullMin = 115;          // 125
uint8_t YnullMin = 115;          // 113
uint8_t RnullMin = 115;          // 113
uint8_t XnullMax = 135;
uint8_t YnullMax = 135;  // 129
uint8_t RnullMax = 135;  // 129

//----------------------------------------------------------
// 実時間加減速（レートリミッター）用の設定・変数

const float ACCEL_TIME_US = 500000.0;                   // 0から最大(254)まで0.5秒（500,000μs）
const float MAX_CHANGE_PER_US = 254.0 / ACCEL_TIME_US; // 1μsあたりの最大変化量

// 逆転時に挟む強制停止時間（0.2秒 = 200,000μs）
const int64_t REVERSE_STOP_TIME_US = 200000LL;

float amtCurrentPWM[4] = {0.0, 0.0, 0.0, 0.0};         // 各輪の滑らかな現在出力値(float)
int64_t lastTime = 0;                                   // 前回の実行時刻を記録
int64_t reverseStopUntil[4] = {0, 0, 0, 0};             // 各輪の逆転停止解除時刻（0: 未設定）
bool pendingReverse[4] = {false, false, false, false};  // 減速完了後の逆転待ちフラグ

// 前回の回転方向状態を保持 (1: 正転, -1: 逆転, 0: 停止)
int prevDir[4] = {0, 0, 0, 0};

// 4輪のピンペアを2次元配列化（ループ処理用）
const uint8_t MOTOR_PINS[4][2] = {
  {M1a, M1b}, // i=0: M1 (aピン, bピン)
  {M2a, M2b}, // i=1: M2 (aピン, bピン)
  {M3a, M3b}, // i=2: M3 (aピン, bピン)
  {M4a, M4b}  // i=3: M4 (aピン, bピン)
};

// シリアルプロッター／デバッグ出力用
uint32_t lastPrintTime = 0;
int targetDebug[4];
int outputDebug[4];

//----------------------------------------------------------

void setup() {
  // シリアル通信速度設定 (制御ループ遅延を防ぐため115200bps)
  Serial.begin(115200);

  // CAN通信設定
  if (!twai_init()) {
    Serial.println("TWAI init failed at setup");
    while (1)
      ;
  }

  // 受信タスク開始（コールバック代わり）
  xTaskCreatePinnedToCore(
    twai_receive_task,
    "TWAI_RX_TASK",
    4096,
    NULL,
    10,
    &twai_rx_task_handle,
    0);

  Serial.println("TWAI initialized and RX task started");

  // setup内でピンの出力設定と初期0V(LOW)出力を完了しておく
  for (int i = 0; i < 4; i++) {
    pinMode(MOTOR_PINS[i][0], OUTPUT);
    pinMode(MOTOR_PINS[i][1], OUTPUT);
    digitalWrite(MOTOR_PINS[i][0], LOW);
    digitalWrite(MOTOR_PINS[i][1], LOW);
  }

  pinMode(STBY, OUTPUT);    // CANレシーバーSTBY
  digitalWrite(STBY, LOW);  // スリープ解除

  // 時間の初期値を設定
  lastTime = esp_timer_get_time();
}

void loop() {
  twai_status_info_t st;
  twai_get_status_info(&st);
  Serial.printf("State=%d  TXerr=%d  RXerr=%d\n", st.state, st.tx_error_counter, st.rx_error_counter);
  //-------------------------------------------------------------------------
  // CAN受信データ処理部
  taskENTER_CRITICAL(&can_data_mux);
  candata = msgStr;
  taskEXIT_CRITICAL(&can_data_mux);
  if (candata < 0) {
    X = 127;
    Y = 127;
    R = 127;
  } else if (candata % 10 == 1) {
    X = (candata / 10000000LL) % 1000;
    Y = (candata / 10000LL) % 1000;
    R = (candata / 10) % 1000;
  }

  //------------------------------------------------------------------------
  // モータ出力処理部

  if (X <= XnullMin) {
    X1 = map(X, 0, XnullMin, -254, -1);
  } else if (XnullMax <= X) {
    X1 = map(X, XnullMax, 255, 1, 254);
  } else {
    X1 = 0;
  }

  if (Y <= YnullMin) {
    Y1 = map(Y, 0, YnullMin, -254, -1);
  } else if (YnullMax <= Y) {
    Y1 = map(Y, YnullMax, 255, 1, 254);
  } else {
    Y1 = 0;
  }

  if (R <= RnullMin) {
    R1 = map(R, 0, RnullMin, -254, -1);
  } else if (RnullMax <= R) {
    R1 = map(R, RnullMax, 255, 1, 254);
  } else {
    R1 = 0;
  }

  // 縦、横、回転を重ねた回転数(マイナスあり)
  mathM[0] = (Y1 + X1 + R1);
  mathM[1] = (-Y1 + X1 + R1);
  mathM[2] = (-Y1 + X1 - R1);
  mathM[3] = (-Y1 - X1 + R1);

  for (int i = 0; i < 4; i++) {
    pwmM[i] = abs(mathM[i]);
  }

  for (char i = 0; i < 4; i++) {
    if (max_m < pwmM[i]) {
      max_m = pwmM[i];
    }
  }
  if (253 < max_m) {
    for (int i = 0; i < 4; i++) {
      pwmM[i] = 254 * pwmM[i] / max_m;
    }
  }

  // ==========================================
  // 【実時間ベースの加減速 ＆ シンプル出力処理部】
  // ==========================================

  // 1. 前回の処理からの経過時間（マイクロ秒）を取得
  int64_t currentTime = esp_timer_get_time();
  float deltaTime = (float)(currentTime - lastTime);
  lastTime = currentTime;

  // 2. このループで最大どこまで変化してよいかを計算
  float maxStep = MAX_CHANGE_PER_US * deltaTime;

  for (int i = 0; i < 4; i++) {
    // 3. 元の比率計算から、正負を復活させた「最終的な各輪の目標値 (-254 〜 254)」を作る
    int targetValue = (mathM[i] >= 0) ? pwmM[i] : -pwmM[i];
    targetDebug[i] = targetValue; // シリアル出力用

    // 3.5 逆転検出：目標と現在出力の符号が異なる場合
    // → 急停止はせず、通常の加減速レート（0.5秒基準）のまま0まで減速させる
    bool isReversing = (targetValue != 0 && amtCurrentPWM[i] != 0.0 &&
        ((amtCurrentPWM[i] > 0 && targetValue < 0) ||
         (amtCurrentPWM[i] < 0 && targetValue > 0)));

    if (isReversing) {
      targetValue = 0;          // 一時的に目標を0へ差し替え（通常レートで減速）
      pendingReverse[i] = true;
    } else if (targetValue == 0) {
      pendingReverse[i] = false; // 目標が0になったら逆転はキャンセル
    }

    // 3.6 減速が完了して0に到達したら、0.2秒の停止タイマーを開始
    if (pendingReverse[i] && amtCurrentPWM[i] == 0.0 && reverseStopUntil[i] == 0) {
      reverseStopUntil[i] = currentTime + REVERSE_STOP_TIME_US;
      pendingReverse[i] = false;
    }

    // 3.7 停止中は出力を0に保持し、0.2秒経過後にタイマーを解除して逆転を許可
    if (currentTime < reverseStopUntil[i]) {
      amtCurrentPWM[i] = 0.0;
      targetValue = 0;
    } else if (reverseStopUntil[i] != 0) {
      reverseStopUntil[i] = 0;
      pendingReverse[i] = false;
    }

    // 4. 目標値に向けて現在値をじわじわ近づける
    if (amtCurrentPWM[i] < targetValue) {
      amtCurrentPWM[i] += maxStep;
      if (amtCurrentPWM[i] > targetValue) amtCurrentPWM[i] = targetValue;
    } else if (amtCurrentPWM[i] > targetValue) {
      amtCurrentPWM[i] -= maxStep;
      if (amtCurrentPWM[i] < targetValue) amtCurrentPWM[i] = targetValue;
    }

    // 5. 型キャスト丸め処理
    int outputPWM = (int)round(amtCurrentPWM[i]);
    outputDebug[i] = outputPWM; // シリアル出力用

    // 今回の回転方向状態を取得 (1: 正転, -1: 逆転, 0: 停止)
    int currentDir = 0;
    if (outputPWM > 0) currentDir = 1;
    else if (outputPWM < 0) currentDir = -1;

    // 6. 向き・状態が変化した時だけ attach / detach を切替
    if (currentDir != prevDir[i]) {
      if (currentDir == 1) { // 正転へ切り替え
        if (prevDir[i] == -1) { // 逆転中だった場合のみbピンを解放
          ledcDetach(MOTOR_PINS[i][1]);
          pinMode(MOTOR_PINS[i][1], OUTPUT); // ledcDetachでGPIO設定が解除されるため再設定
          digitalWrite(MOTOR_PINS[i][1], LOW);
        }
        ledcAttach(MOTOR_PINS[i][0], Hz, 8);
      } else if (currentDir == -1) { // 逆転へ切り替え
        if (prevDir[i] == 1) { // 正転中だった場合のみaピンを解放
          ledcDetach(MOTOR_PINS[i][0]);
          pinMode(MOTOR_PINS[i][0], OUTPUT); // ledcDetachでGPIO設定が解除されるため再設定
          digitalWrite(MOTOR_PINS[i][0], LOW);
        }
        ledcAttach(MOTOR_PINS[i][1], Hz, 8);
      } else { // 停止へ切り替え
        if (prevDir[i] == 1) {
          ledcDetach(MOTOR_PINS[i][0]);
          pinMode(MOTOR_PINS[i][0], OUTPUT); // ledcDetachでGPIO設定が解除されるため再設定
        }
        if (prevDir[i] == -1) {
          ledcDetach(MOTOR_PINS[i][1]);
          pinMode(MOTOR_PINS[i][1], OUTPUT);
        }
        digitalWrite(MOTOR_PINS[i][0], LOW);
        digitalWrite(MOTOR_PINS[i][1], LOW);
      }
      prevDir[i] = currentDir; // 状態記憶を更新
    }

    // 7. PWM出力（方向変更が不要な場合はこのWrite処理のみ実行）
    if (currentDir == 1) {
      ledcWrite(MOTOR_PINS[i][0], outputPWM);
    } else if (currentDir == -1) {
      ledcWrite(MOTOR_PINS[i][1], abs(outputPWM));
    }
  }

  // ==========================================
  // 【デバッグ用シリアル出力（20ms周期）】v
  // ==========================================
  if (millis() - lastPrintTime >= 20) {
    lastPrintTime = millis();
    // M1の目標値と実際の台形追従PWM出力をシリアルプロッター出力フォーマットで送信
    Serial.printf("M1_Target:%d,M1_Output:%d\n", targetDebug[0], outputDebug[0]);
  }

  max_m = 0;
  vTaskDelay(pdMS_TO_TICKS(1));
}