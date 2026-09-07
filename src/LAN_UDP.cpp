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
地にも行われますように。 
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

#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#include <utility/w5100.h>
#include "driver/twai.h"  //CANライブラリ
#define W5500_CS 1
#define TWAI_TX_PIN GPIO_NUM_5
#define TWAI_RX_PIN GPIO_NUM_4
EthernetUDP Udp;

byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0x02 };
IPAddress localIP(192, 168, 0, 43);
const unsigned int localPort = 8931;
char packetBuffer[8];
int PNLED_PW = 0, PNLED_Est = 21, PNLED_EM = 10, PNLED_Snd = 20;
unsigned long sec00 = 0, sec_Snd = 0;
unsigned long lsec00 = 0;
int64_t msg_CAN_send;
int CAN_ID = 2;  //0x002(16進数)
//CAN受信メッセージ格納部分(int64型)
int64_t msg_CAN_recv;
static portMUX_TYPE can_data_mux = portMUX_INITIALIZER_UNLOCKED;
int losttime00 = 0, lostEther = 0;

// TWAI を初期化する関数（再利用用）
bool twai_init() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TWAI_TX_PIN, TWAI_RX_PIN, TWAI_MODE_NORMAL);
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
      Serial.println("ERROR : BUS OFF detected >> Re-init driver...");
      // 一旦止めて入れ直す
      twai_stop();
      twai_driver_uninstall();
      if (!twai_init()) {
        Serial.println("[FATAL]ERROR : TWAI re-init failed");
        digitalWrite(PNLED_EM, HIGH);
        vTaskDelay(pdMS_TO_TICKS(1000));
        continue;
      }
      Serial.println("[INFO] TWAI re-initialized");
      continue;
    }
    // 通常受信
    if (twai_receive(&rx_msg, pdMS_TO_TICKS(1000)) == ESP_OK) {
      digitalWrite(PNLED_EM, LOW);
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

// ===============================
// CAN SEND
// ===============================
void CAN_send() {
  twai_status_info_t st;
  twai_get_status_info(&st);
  //Serial.printf("State=%d  TXerr=%d  RXerr=%d\n", st.state, st.tx_error_counter, st.rx_error_counter);
  Udp.read((uint8_t *)&msg_CAN_send, 8);
  /*Serial.print("\nPacketSIZE >> ");
    Serial.println(packetSize);
    Serial.print("\nRecv: ");
    Serial.println(msg_CAN_send);*/
  digitalWrite(PNLED_Snd, HIGH);
  //CANメッセージ送信処理
  twai_message_t tx_msg;       //CANで送るメッセージを格納してる変数(int関数:文字列)
  tx_msg.identifier = CAN_ID;  //IDは数字が小さいほど優先度が高い
  tx_msg.extd = 0;
  tx_msg.flags = TWAI_MSG_FLAG_NONE;
  tx_msg.rtr = 0;
  //tx_msg.data_length_code = 8; //8文字送信
  memcpy(tx_msg.data, &msg_CAN_send, sizeof(msg_CAN_send));
  tx_msg.data_length_code = sizeof(msg_CAN_send);
  // 送信
  if (twai_transmit(&tx_msg, pdMS_TO_TICKS(1000)) == ESP_OK) {
    /*
    Serial.print("CAN Message sent: ");
    Serial.println(msg_CAN_send);
    */
    digitalWrite(PNLED_Snd, HIGH);
  } else {
    
    //Serial.println("Message send failed");
    digitalWrite(PNLED_Snd, LOW);
    digitalWrite(PNLED_EM, HIGH);
    
  }
}

void setup() {
  pinMode(PNLED_PW, OUTPUT);
  pinMode(PNLED_Est, OUTPUT);
  pinMode(PNLED_Snd, OUTPUT);
  pinMode(PNLED_EM, OUTPUT);
  digitalWrite(PNLED_PW, HIGH);
  Serial.begin(115200);  //シリアル通信速度設定
  //CANのsetup
  if (!twai_init()) {
    Serial.println("TWAI init failed at setup");
    digitalWrite(PNLED_Est, LOW);
    digitalWrite(PNLED_EM, HIGH);
    while (1) {
      Serial.println("Plz reccomand to restart ESP32.");
    }
  }
  xTaskCreate(twai_receive_task, "TWAI_RX", 4096, NULL, 5, NULL);
  Serial.println("TWAI initialized and RX task started");
  digitalWrite(PNLED_EM, LOW);
  SPI.begin(2, 8, 3, W5500_CS);  //PIN(SCK, MISO, MOSI, CS)
  Ethernet.init(W5500_CS);
  Ethernet.begin(mac, localIP);
  if (Ethernet.linkStatus() == LinkOFF) {
    Serial.println("Cable disconnected");
    digitalWrite(PNLED_EM, HIGH);
    digitalWrite(PNLED_Est, LOW);
  } else {
    digitalWrite(PNLED_EM, LOW);
  }
  Serial.print("IP: ");
  Serial.println(Ethernet.localIP());
  Udp.begin(localPort);
  Serial.println("\nUDP Receiver Start");
  digitalWrite(PNLED_Est, HIGH);
}

void loop() {
  if (Ethernet.linkStatus() == LinkOFF) {
    //Serial.println("Cable disconnected");
    digitalWrite(PNLED_Est, LOW);
    digitalWrite(PNLED_EM, HIGH);
  }else{
    digitalWrite(PNLED_Est, HIGH);
    digitalWrite(PNLED_EM, LOW);
  }
  int packetSize = Udp.parsePacket();
  if (packetSize > 0) {
    CAN_send();
    sec_Snd = esp_timer_get_time();
  } else if (esp_timer_get_time() - sec_Snd > 1000000) {
    msg_CAN_send = -1;
    CAN_send();
  }
}