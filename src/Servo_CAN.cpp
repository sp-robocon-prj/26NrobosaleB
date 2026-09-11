#include <Arduino.h>
#include <ESP32Servo.h>
int arm = 1500;
int belcon = 0;
int data = 0;
volatile int rjor_limit = 0;  //リミットスイッチの状態(ISRで更新するためvolatile)
int64_t now_time = 0;
const int belcon_pin = 8;
const int rjor_limit_pin = 2;
int64_t msg_CAN_send;
#include <ESP32Servo.h>
Servo esc;
void Rjor_limit(void);
//------------------------------------------------------
//CAN通信関連設定



#include "driver/twai.h"  //CANライブラリ

// CANピン設定
#define TWAI_TX_PIN GPIO_NUM_5
#define TWAI_RX_PIN GPIO_NUM_4
const int STBY = 21;  //6

//CAN_ID(0~2047の範囲で入力　IDは小さいほど優先度が高くなる)
int CAN_ID = 5;  //0x???(16進数)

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
// CAN SEND
// ===============================
void CAN_send() {
  // ISRで更新される64bit変数のため、コピー時にクリティカルセクションで保護
  int64_t msg_send;
  taskENTER_CRITICAL(&can_data_mux);
  msg_send = msg_CAN_send;
  taskEXIT_CRITICAL(&can_data_mux);

  twai_status_info_t st;
  twai_get_status_info(&st);
  //Serial.printf("State=%d  TXerr=%d  RXerr=%d\n", st.state, st.tx_error_counter, st.rx_error_counter);

  /*Serial.print("\nPacketSIZE >> ");
    Serial.println(packetSize);
    Serial.print("\nRecv: ");
    Serial.println(msg_CAN_send);*/
  //CANメッセージ送信処理
  twai_message_t tx_msg;       //CANで送るメッセージを格納してる変数(int関数:文字列)
  tx_msg.identifier = CAN_ID;  //IDは数字が小さいほど優先度が高い
  tx_msg.extd = 0;
  tx_msg.flags = TWAI_MSG_FLAG_NONE;
  tx_msg.rtr = 0;
  //tx_msg.data_length_code = 8; //8文字送信
  memcpy(tx_msg.data, &msg_send, sizeof(msg_send));
  tx_msg.data_length_code = sizeof(msg_send);
  // 送信
  twai_transmit(&tx_msg, pdMS_TO_TICKS(1000));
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
      memcpy(&msg_CAN_recv, rx_msg.data, 8);
      taskEXIT_CRITICAL(&can_data_mux);
    } else {
      // 受信タイムアウト時はフェイルセーフ値を設定
      taskENTER_CRITICAL(&can_data_mux);
      msg_CAN_recv = -1;
      taskEXIT_CRITICAL(&can_data_mux);
    }
  }
}

//PWM周波数
int Hz = 800;  //PWM周波数

void setup() {
  //シリアル通信速度設定
  Serial.begin(115200);

  esc.setPeriodHertz(50);
  esc.attach(7);
  esc.writeMicroseconds(1500);
  delay(1000);
  pinMode(belcon_pin, OUTPUT);
  digitalWrite(belcon_pin, LOW);
  ledcAttach(belcon_pin, Hz, 8);
  pinMode(rjor_limit_pin, INPUT_PULLUP);
  // 起動直後に現在のスイッチ状態を送信値へ反映(0のまま飛ぶのを防ぐ)
  rjor_limit = digitalRead(rjor_limit_pin);
  msg_CAN_send = (rjor_limit == HIGH) ? 15 : 5;
  attachInterrupt(digitalPinToInterrupt(rjor_limit_pin), Rjor_limit, CHANGE);
  pinMode(6, OUTPUT);
  digitalWrite(6, LOW);
  ledcAttach(6, Hz, 8);
  ledcWrite(6, 127);
  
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

  pinMode(STBY, OUTPUT);    //CANレシーバーSTBY
  digitalWrite(STBY, LOW);  //スリープ解除
}

void loop() {
  //--------------------------------------------------------------------
  //CAN状態表示

  twai_status_info_t st;
  twai_get_status_info(&st);



  //-------------------------------------------------------------------------
  //CAN受信データ処理部
  taskENTER_CRITICAL(&can_data_mux);
  candata = msg_CAN_recv;
  taskEXIT_CRITICAL(&can_data_mux);
  if (candata < 0) {
    arm = 1500;
    belcon = 0;
  } else if (candata % 10 == 1) {
    arm = candata / 10000000000LL % 10000;
  } else if (candata % 10 == 3) {
    belcon = (candata / 10) % 1000;
  }


  if (arm != 1500) {  //正転
    esc.writeMicroseconds(arm);
    data = arm;
  } else {
    esc.writeMicroseconds(data > 1500 ? 1510 : 1490);
  }

  CAN_send();

  ledcWrite(belcon_pin, belcon);
  vTaskDelay(pdMS_TO_TICKS(1));
}

void IRAM_ATTR Rjor_limit(void) {
  // チャタリング除去(前回割り込みから20ms未満は無視)
  static uint32_t last_ms = 0;
  uint32_t ms = millis();
  if (ms - last_ms < 20) {
    return;
  }
  last_ms = ms;

  // ピンの実際の状態を読み取る(プルアップなので押したらLOW)
  rjor_limit = digitalRead(rjor_limit_pin);

  // 64bit変数の撕裂(tearing)を防ぐためクリティカルセクションで保護
  taskENTER_CRITICAL(&can_data_mux);
  msg_CAN_send = (rjor_limit == HIGH) ? 15 : 5;
  taskEXIT_CRITICAL(&can_data_mux);
}