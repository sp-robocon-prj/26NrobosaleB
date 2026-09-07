int arm = 1500;
int belcon = 0;
int data = 0;
const int belcon_pin = 2;

#include <ESP32Servo.h>
Servo esc;

//------------------------------------------------------
//CAN通信関連設定

//識別番号
const int s1 = 7;
const int s2 = 8;
//const int s3 = 3;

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

      Serial.print("[Callback] Received bytes: ");
      for (int i = 0; i < rx_msg.data_length_code; i++) {
        Serial.printf("%02X ", rx_msg.data[i]);
      }
      Serial.println();

      taskENTER_CRITICAL(&can_data_mux);
      memcpy(&msg_CAN_recv, rx_msg.data, 8);
      taskEXIT_CRITICAL(&can_data_mux);
      Serial.print("Received int64: ");
      Serial.println(msg_CAN_recv);
    }
  }
}

//PWM周波数
int Hz = 800;  //PWM周波数

void setup() {
  //シリアル通信速度設定
  Serial.begin(9600);

  esc.setPeriodHertz(50);
  esc.attach(3);
  esc.writeMicroseconds(1500);
  delay(1000);
  pinMode(belcon_pin, OUTPUT);
  digitalWrite(belcon_pin, LOW);
  ledcAttach(belcon_pin, Hz, 8);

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
    arm = 1500;
    belcon = 0;
  } else if (candata % 10 == 1) {
    arm = candata / 10000000000LL;
  } else if (candata % 10 == 3) {
    belcon = (candata / 10) % 1000;
  }


  if (arm != 1500) {  //正転
    esc.writeMicroseconds(arm);
    data = arm;
  } else {
    esc.writeMicroseconds(data > 1500 ? 1510 : 1490);
  }

  ledcWrite(belcon_pin, belcon);
  vTaskDelay(pdMS_TO_TICKS(1));
}