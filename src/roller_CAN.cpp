#include <VescUart.h>
#include <Ticker.h>
#include <stdio.h>
#include <Arduino.h>

int target_erpm = 0;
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
volatile int64_t msgStr;
int64_t candata;  //保持データ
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
      memcpy((void *)&msgStr, rx_msg.data, 8);
      taskEXIT_CRITICAL(&can_data_mux);
      Serial.print("Received int64: ");
      Serial.println(msgStr);
    } else {
      Serial.println("No data!");
      taskENTER_CRITICAL(&can_data_mux);
      msgStr = -1;
      taskEXIT_CRITICAL(&can_data_mux);
    }
  }
}


// オブジェクトの宣言（これが抜けているとエラーになります）
VescUart VESC;
HardwareSerial VescSerial(1);  // Serial1を使用

// ピン番号の定義
#define V_RXD 0
#define V_TXD 7

void setup() {
  Serial.begin(115200);
  //CAN通信設定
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

  pinMode(STBY, OUTPUT);    //CANレシーバーSTBY
  digitalWrite(STBY, LOW);  //スリープ解除

  VescSerial.begin(115200, SERIAL_8N1, V_RXD, V_TXD);

  // 宣言した VESC にシリアルポートを紐付ける
  VESC.setSerialPort(&VescSerial);
}

void loop() {
  //--------------------------------------------------------------------
  //CAN状態表示

  twai_status_info_t st;
  twai_get_status_info(&st);

  /*Serial.printf("State=%d  TXerr=%d  RXerr=%d\n",
                st.state,
                st.tx_error_counter,
                st.rx_error_counter);
*/
  // 送信メッセージ作成
  /* //範囲コメントアウト

  twai_message_t tx_msg; //CANで送るメッセージを格納してる変数(String関数:文字列)
  tx_msg.identifier = CAN_ID; //ID指定(IDは数字が小さいほど優先度が高い)
  tx_msg.extd = 0;
  tx_msg.flags = TWAI_MSG_FLAG_NONE; 
  tx_msg.rtr = 0;
  tx_msg.data_length_code = 7; //7文字送信
  const char *msg1 = "outlook";
  memcpy(tx_msg.data, msg1, 7);

  // 送信
  if (twai_transmit(&tx_msg, pdMS_TO_TICKS(1000)) == ESP_OK) {
    Serial.println("Message sent: outlook");
  } else {
    Serial.println("Message send failed");
  }
  //*/

  //-------------------------------------------------------------------------
  //CAN受信データ処理部
  //随時新しい変数を導入した場合割る位置を変更
  int64_t candata;  //保持データ
  taskENTER_CRITICAL(&can_data_mux);
  candata = msgStr;
  taskEXIT_CRITICAL(&can_data_mux);
  if (candata < 0) {
    target_erpm = 0;
  } else if (candata % 10 == 2) {
    target_erpm = (candata / 10000000000LL) % 100000;
  }
  VESC.setRPM(target_erpm);  // これでエラーが消えます

  if (VESC.getVescValues()) {
    Serial.print("Target: ");
    Serial.print(target_erpm);
    Serial.print(" ERPM | Current: ");
    Serial.print(VESC.data.rpm);
    Serial.println(" ERPM");
  } else {
    Serial.println("通信エラー：配線かVESCの設定を確認してください");
  }
  vTaskDelay(pdMS_TO_TICKS(1));
}