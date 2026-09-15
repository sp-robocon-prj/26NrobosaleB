/* 
Our Father in heaven, 
天におられるわたしたちの父よ、 
hallowed be your name, 
み名が聖とされますように。 
your kingdom come, 
み国が来ますように。 
your will be done, 
みこころが天に行われるとおり 
on earth as in heaven. 
地にも行われますように. 
Give us today our daily bread. 
わたしたちの日ごとの糧を、今日もお与えください。 
Forgive us our sins 
わたしたちの罪をおゆるしください。 
as we forgive those who sin against us. 
わたしたちも人をゆるします。 
Lead us not into temptation 
わたしたちを誘惑におちいらせず、 
but deliver us from evil. 
悪からお救いください。 
Amen. 
アーメン 
*/

//神頼み

#include <Arduino.h>
#include <SCServo.h>
#include "driver/twai.h"
#define TWAI_RX_PIN GPIO_NUM_4
#define TWAI_TX_PIN GPIO_NUM_5

const int S_RXD = 7;
const int S_TXD = 6;
const int SERVO_ID = 1;          // 制御対象のサーボID
const int sts_max = 3900;        // リミット位置
const int sts_min = 0;           // 原点位置
const int sts_lowspeed = 500;    // 通常回転速度(sts3215の仕様上の最高速度は約2400〜3000)
const int sts_highspeed = 1000;   // 通常回転速度(sts3215の仕様上の最高速度は約2400〜3000)
const int sts_speed_bk = 2500;   // 原点復帰時の高速回転速度
const uint8_t accel = 50;        // 加速度
const uint8_t accel_bk = 100;    // 原点復帰時の加速度
int round_pog = 0;               // 現在位置
int target_vector = 292;         // 通常移動量
int downround = 13;              // 下降LOW
int lowup = 5;                   // 上昇LOW
int speedup = 15;                // 上昇HIGH
unsigned long breaktime = 0;
SMS_STS sts;
TaskHandle_t Core0TaskHandle = NULL;
int CAN_ID = 300;
TaskHandle_t twai_rx_task_handle = NULL;
int64_t msgStr = 0;
volatile bool is_msg_received = false;
volatile int64_t shared_received_int = 0;
SemaphoreHandle_t servoMutex = NULL;
int64_t received_msg;
int digit0 = 0, digit1 = 0, digit2 = 0, digit3 = 0;
// 64bit変数をマルチコア間保護するためのスピンロック
portMUX_TYPE msgMux = portMUX_INITIALIZER_UNLOCKED;

void BGTask(void *pvParameters){
  for(;;){
    if(xSemaphoreTake(servoMutex, pdMS_TO_TICKS(50)) == pdTRUE){
      if(sts.FeedBack(SERVO_ID) != -1){

      }else{
        Serial.print("ID >> ");
        Serial.print(SERVO_ID);
        Serial.println("からのデータ受信に失敗しました。");
      }
      xSemaphoreGive(servoMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// TWAI を初期化する関数
bool twai_init(){
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TWAI_TX_PIN, TWAI_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if(twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK){
    return false;
  }
  if(twai_start() != ESP_OK){
    twai_driver_uninstall();
    return false;
  }
  return true;
}

void twai_receive_task(void *arg){
  twai_message_t rx_msg;
  while (1){
    twai_status_info_t st;
    twai_get_status_info(&st);
    if(st.state == TWAI_STATE_BUS_OFF){ // バス状態チェック
      twai_stop();
      twai_driver_uninstall();
      if(!twai_init()){
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
      continue;
    }
    
    // 通常受信
    if(twai_receive(&rx_msg, pdMS_TO_TICKS(1000)) == ESP_OK){
      for(int i = 0; i < rx_msg.data_length_code; i++){ }
      int64_t temp_msg = 0;
      memcpy(&temp_msg, rx_msg.data, (rx_msg.data_length_code > 8) ? 8 : rx_msg.data_length_code);
      // クリティカルセクションで64bit代入を保護
      portENTER_CRITICAL(&msgMux);
      shared_received_int = temp_msg;
      is_msg_received = true;
      portEXIT_CRITICAL(&msgMux);
    }else{
      vTaskDelay(pdMS_TO_TICKS(1)); // WDTリセット防止
    }
  }
}

void setup(){
  Serial.begin(115200);
  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  sts.pSerial = &Serial1;
  interference_down = adjustment_pog00 * adjustment_pog01;  // 減衰値の総和を計算
  servoMutex = xSemaphoreCreateMutex();
  vTaskDelay(pdMS_TO_TICKS(100));
  twai_init();
  xTaskCreatePinnedToCore(twai_receive_task, "TWAI_RX_TASK", 4096, NULL, 10, &twai_rx_task_handle, 0);
  xTaskCreate(BGTask, "ServoReadTask", sts_max, NULL, 1, &Core0TaskHandle);
  if (xSemaphoreTake(servoMutex, pdMS_TO_TICKS(500)) == pdTRUE) {  //起動時初期位置（0）へ復帰させる
    sts.WritePosEx(SERVO_ID, sts_min, sts_speed_bk, accel_bk);
    xSemaphoreGive(servoMutex);
    vTaskDelay(pdMS_TO_TICKS(1500)); // 移動完了までしっかり待つ
  }
}

void loop(){
  bool msg_available = false;
  int64_t current_msg = 0;
  portENTER_CRITICAL(&msgMux);
  if(is_msg_received){
    is_msg_received = false;
    current_msg = shared_received_int;
    msg_available = true;
  }
  portEXIT_CRITICAL(&msgMux);
  if(msg_available){
    if (current_msg % 10 == 4) {  // 1の位が4のデータのみ処理対象
      digit0 = current_msg % 10;
      digit1 = (current_msg / 10) % 10;
      digit2 = (current_msg / 100) % 10;
      digit3 = current_msg / 1000;
      if(xSemaphoreTake(servoMutex, pdMS_TO_TICKS(100)) == pdTRUE){
        do{
          int read_val = sts.ReadPos(SERVO_ID);
          if(read_val == -1){  // エラー値(FF等)の場合はスキップ
            break; 
          }
          round_pog = read_val & 0x0FFF; 
          if(digit3 == 1){  // grafhResetが1の時：原点復帰
            sts.WritePosEx(SERVO_ID, sts_min, sts_speed_bk, accel_bk);
            downcounter = 0;
            xSemaphoreGive(servoMutex);
            vTaskDelay(pdMS_TO_TICKS(1500)); //0に戻りきるまで待つ
            xSemaphoreTake(servoMutex, portMAX_DELAY);
          }
          if(digit2 == 1){  // grafhが1の時：次の位置へ
            int next_pos = round_pog - downround;  // 次の目標位置を計算
            sts.WritePosEx(SERVO_ID, next_pos, sts_speed, accel);
            xSemaphoreGive(servoMutex);
            vTaskDelay(pdMS_TO_TICKS(10)); //移動のための待機
            xSemaphoreTake(servoMutex, portMAX_DELAY);
          }else if(digit1 == 1){ //40の場合：その場で停止
            int next_pos = round_pog + speedup;  // 次の目標位置を計算
            if(next_pos >= sts_max){  // 4095(1回転)を超える場合の処理
              sts.WritePosEx(SERVO_ID, sts_min, sts_speed_bk, accel_bk);
              xSemaphoreGive(servoMutex);
              vTaskDelay(pdMS_TO_TICKS(1500)); //0に戻りきるまで待つ
              xSemaphoreTake(servoMutex, portMAX_DELAY);
            }else{  //通常移動
              sts.WritePosEx(SERVO_ID, next_pos, sts_speed, accel);
              xSemaphoreGive(servoMutex);
              vTaskDelay(pdMS_TO_TICKS(15)); //移動のための待機
              xSemaphoreTake(servoMutex, portMAX_DELAY);
            }
          }else if(digit0 == 1){  // grafhが1の時：次の位置へ
            int next_pos = round_pog + lowup;  // 次の目標位置を計算
            if(next_pos >= sts_max){  // 4095(1回転)を超える場合の処理
              sts.WritePosEx(SERVO_ID, sts_min, sts_speed_bk, accel_bk);
              xSemaphoreGive(servoMutex);
              vTaskDelay(pdMS_TO_TICKS(1500)); //0に戻りきるまで待つ
              xSemaphoreTake(servoMutex, portMAX_DELAY);
            }else{  //通常移動
              sts.WritePosEx(SERVO_ID, next_pos, sts_speed, accel);
              xSemaphoreGive(servoMutex);
              vTaskDelay(pdMS_TO_TICKS(10)); //移動のための待機
              xSemaphoreTake(servoMutex, portMAX_DELAY);
            }
          }else{}
        } while(0); 
        xSemaphoreGive(servoMutex);
      }
    }else{ }
  }
  vTaskDelay(pdMS_TO_TICKS(1)); 
}