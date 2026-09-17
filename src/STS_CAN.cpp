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

//CAN受信メッセージ格納部分(int64_t型)
int64_t msg_CAN_recv;
int64_t candata;
static portMUX_TYPE can_data_mux = portMUX_INITIALIZER_UNLOCKED;

const int S_RXD = 7;
const int S_TXD = 6;
const int SERVO_ID = 1;          // 制御対象のサーボID
const int sts_max = 3900;        // リミット位置
const int sts_min = 0;           // 原点位置
const int low_speed = 500;         // 低速
const int high_speed = 1000;      // 高速
const uint8_t accel = 0;        // 加速度 微調整においてカスなため
const uint8_t accel_bk = 100;    // 原点復帰時の加速度
const int sts_speed_RE = 2500; // 原点復帰時の回転速度
int target_pos = 0;               // 現在位置
//20ms周期
//------------------------------------------
//10秒で3900回転する場合の計算式
//3900回転 / 10秒 = 390回転/秒
//390回転/秒 * 20ms = 7.8回転 ≒ 8回転
//------------------------------------------
int Downround = 16;              // 下降LOW
int Lowup = 16;                   // 上昇LOW
int Speedup = 32;                // 上昇HIGH
SMS_STS sts;
TaskHandle_t Core0TaskHandle = NULL;
int CAN_ID = 300;
TaskHandle_t twai_rx_task_handle = NULL;
int64_t msgStr = 0;
volatile bool is_msg_received = false;
volatile int64_t shared_received_int = 0;
SemaphoreHandle_t servoMutex = NULL;
int64_t received_msg;
int lowup = 0, highup = 0, down = 0, reset = 0;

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
      portENTER_CRITICAL(&can_data_mux);
      memcpy(&msg_CAN_recv, rx_msg.data, 8);
      portEXIT_CRITICAL(&can_data_mux);
    }else{
      portENTER_CRITICAL(&can_data_mux);
      msg_CAN_recv = -1;
      portEXIT_CRITICAL(&can_data_mux);
    }
  }
}

int64_t now = 0;
int64_t prev = 0;

void setup(){
  Serial.begin(115200);
  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  sts.pSerial = &Serial1;
  servoMutex = xSemaphoreCreateMutex();
  vTaskDelay(pdMS_TO_TICKS(100));
  twai_init();
  xTaskCreatePinnedToCore(twai_receive_task, "TWAI_RX_TASK", 4096, NULL, 10, &twai_rx_task_handle, 0);
  xTaskCreate(BGTask, "ServoReadTask", sts_max, NULL, 1, &Core0TaskHandle);
  if (xSemaphoreTake(servoMutex, pdMS_TO_TICKS(500)) == pdTRUE) {  //起動時初期位置（0）へ復帰させる
    sts.WritePosEx(SERVO_ID, sts_min, sts_speed_RE, accel_bk);
    xSemaphoreGive(servoMutex);
    vTaskDelay(pdMS_TO_TICKS(1500)); // 移動完了までしっかり待つ
  }
}

void loop(){
  portENTER_CRITICAL(&can_data_mux);
  candata = msg_CAN_recv;
  portEXIT_CRITICAL(&can_data_mux);
  if (candata < 0) {
    lowup = 0;
    highup = 0;
    down = 0;
    reset = 0;
  }else if (candata % 10 == 4) {  // 1の位が4のデータのみ処理対象
    lowup = (candata / 10) % 10;
    highup = (candata / 100) % 10;
    down = (candata / 1000) % 10;
    reset = (candata / 10000) % 10;
  }
  now = esp_timer_get_time();
  if (now - prev >= 20000) {  // 20ms周期で処理
    prev = now;
    if(xSemaphoreTake(servoMutex, pdMS_TO_TICKS(100)) == pdTRUE){
      if(sts.ReadPos(SERVO_ID) != -1)  {// エラー値(FF等)の場合はスキップ
      
        if(reset == 1){  // 原点復帰
          sts.WritePosEx(SERVO_ID, sts_min, sts_speed_RE, accel_bk);
          target_pos = sts_min;
        }else if(down == 1){  // 下降
          target_pos -= Downround;
          if(target_pos < sts_min) target_pos = sts_min;
          sts.WritePosEx(SERVO_ID, target_pos, low_speed, accel);
        }else if(lowup == 1){  // 上昇LOW
          target_pos += Lowup;
          if(target_pos > sts_max) target_pos = sts_max;
          sts.WritePosEx(SERVO_ID, target_pos, low_speed, accel);
        }else if(highup == 1){  // 上昇HIGH
          target_pos += Speedup;
          if(target_pos > sts_max) target_pos = sts_max;
          sts.WritePosEx(SERVO_ID, target_pos, high_speed, accel);
        }
      }
      xSemaphoreGive(servoMutex);
    }
  }

  vTaskDelay(pdMS_TO_TICKS(1)); 
}