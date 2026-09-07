#include <Arduino.h>

int close0 = 127, close1;
int rjor0 = 127, rjor1, katapa, katapa_souten;


//------------------------------------------------------
//CAN通信関連設定

#include "driver/twai.h"  //CANライブラリ

// CANピン設定
#define TWAI_TX_PIN GPIO_NUM_5
#define TWAI_RX_PIN GPIO_NUM_4
const int STBY = 21;  //6

//CAN_ID(0~2047の範囲で入力　IDは小さいほど優先度が高くなる)
int CAN_ID = 300;  //0x???(16進数)

// CAN受信タスクのハンドル
TaskHandle_t twai_rx_task_handle = NULL;

//CAN受信メッセージ格納部分(int64_t型)
int64_t msg_CAN_recv;
int64_t candata;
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

      //Serial.print("[Callback] Received bytes: ");
      for (int i = 0; i < rx_msg.data_length_code; i++) {
        Serial.printf("%02X ", rx_msg.data[i]);
      }
      Serial.println();

      taskENTER_CRITICAL(&can_data_mux);
      memcpy(&msg_CAN_recv, rx_msg.data, 8);
      taskEXIT_CRITICAL(&can_data_mux);
      Serial.print("Received int64: ");
      Serial.println(msg_CAN_recv);
    } else {
      Serial.println("No data!");
      taskENTER_CRITICAL(&can_data_mux);
      msg_CAN_recv = -1;
      taskEXIT_CRITICAL(&can_data_mux);
    }
  }
}

//---------------------------------------------------------
//メカナムホイール関連設定
const uint8_t M1a = 6;   //6
const uint8_t M2a = 10;  //10
const uint8_t M3a = 3;   //3
const uint8_t M4a = 1;   //1
const uint8_t M1b = 8;   //8
const uint8_t M2b = 20;  //20
const uint8_t M3b = 2;   //2
const uint8_t M4b = 0;   //0

//PWM周波数
int Hz = 800;  //PWM周波数



//----------------------------------------------------------

void setup() {
  //シリアル通信速度設定
  Serial.begin(9600);

  //CAN通信設定
  if (!twai_init()) {
    Serial.println("TWAI init failed at setup");
    while (1);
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

  //ピン出力設定
  pinMode(M1a, OUTPUT);
  pinMode(M1b, OUTPUT);
  pinMode(M2a, OUTPUT);
  pinMode(M2b, OUTPUT);
  pinMode(M3a, OUTPUT);
  pinMode(M3b, OUTPUT);
  pinMode(M4a, OUTPUT);
  pinMode(M4b, OUTPUT);

  digitalWrite(M1a, LOW);
  digitalWrite(M2a, LOW);
  digitalWrite(M3a, LOW);
  digitalWrite(M4a, LOW);
  digitalWrite(M1b, LOW);
  digitalWrite(M2b, LOW);
  digitalWrite(M3b, LOW);
  digitalWrite(M4b, LOW);


  pinMode(STBY, OUTPUT);    //CANレシーバーSTBY
  digitalWrite(STBY, LOW);  //スリープ解除

  //PWMピン設定はモータ出力処理部で設定


  //int Bit = 8; //PWM解像度(88 = 256段階)
}

void loop() {
  //--------------------------------------------------------------------
  //CAN状態表示

  twai_status_info_t st;
  twai_get_status_info(&st);

  Serial.printf("State=%d  TXerr=%d  RXerr=%d\n",
                st.state,
                st.tx_error_counter,
                st.rx_error_counter);


  //-------------------------------------------------------------------------
  //CAN受信データ処理部
  taskENTER_CRITICAL(&can_data_mux);
  candata = msg_CAN_recv;
  taskEXIT_CRITICAL(&can_data_mux);
  if (candata < 0) {
    close0 = 127;
    rjor0 = 127;
    katapa_souten = 0;
    katapa = 0;
  } else if (candata % 10 == 2) {
    close0 = (candata / 10000LL) % 1000;
    rjor0 = (candata / 10) % 1000;
    katapa_souten = (candata / 10000000LL) % 1000;
  } else if (candata % 10 == 1) {
    katapa = (candata / 100000000000000LL) % 1000;
  }

  if (close0 < 127) {
    close1 = map(close0, 0, 126, 255, 1);
    close1 = constrain(close1, 1, 255);
    ledcDetach(M1b);
    digitalWrite(M1b, LOW);
    ledcAttach(M1a, 800, 8);
    ledcWrite(M1a, close1);
  } else if (127 < close0) {
    close1 = map(close0, 128, 255, 1, 255);
    close1 = constrain(close1, 1, 255);
    ledcDetach(M1a);
    digitalWrite(M1a, LOW);
    ledcAttach(M1b, 800, 8);
    ledcWrite(M1b, close1);
  } else {
    close1 = 0;
    ledcWrite(M1a, close1);
    ledcWrite(M1b, close1);
    digitalWrite(M1a, 0);
    digitalWrite(M1b, 0);
  }

  //ロジャー
  if (rjor0 < 127) {
    rjor1 = map(rjor0, 0, 126, 255, 1);
    rjor1 = constrain(rjor1, 0, 254);
    ledcDetach(M2b);
    digitalWrite(M2b, LOW);
    ledcAttach(M2a, 800, 8);
    ledcWrite(M2a, rjor1);
  } else if (127 < rjor0) {
    rjor1 = map(rjor0, 128, 255, 1, 255);
    rjor1 = constrain(rjor1, 1, 254);
    ledcDetach(M2a);
    digitalWrite(M2a, LOW);
    ledcAttach(M2b, 800, 8);
    ledcWrite(M2b, rjor1);
  } else {
    rjor1 = 0;
    ledcWrite(M2a, rjor1);
    ledcWrite(M2b, rjor1);
    digitalWrite(M2a, 0);
    digitalWrite(M2b, 0);
  }

  // カタパルト装填
  if (katapa_souten > 0) {
    ledcAttach(M3b, 800, 8);
    ledcWrite(M3b, katapa_souten);
  } else {
    ledcDetach(M3b);
    digitalWrite(M3b, LOW);
  }

  // カタパルト
  if (katapa > 0) {
    ledcAttach(M4a, 800, 8);
    ledcWrite(M4a, katapa);
  } else {
    ledcDetach(M4a);
    digitalWrite(M4a, LOW);
  }
  Serial.println(close1);
  Serial.println(rjor1);
  Serial.println(katapa_souten);
  Serial.println(katapa);
  vTaskDelay(pdMS_TO_TICKS(1));









  //msgStr = 0; //CAN受信内容初期化
}
