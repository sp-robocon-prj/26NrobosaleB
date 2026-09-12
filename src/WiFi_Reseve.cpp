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

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "driver/twai.h"  //CANライブラリ
#include "esp_timer.h"    //タイマー用
#define TWAI_TX_PIN GPIO_NUM_5
#define TWAI_RX_PIN GPIO_NUM_4

WiFiUDP Udp;
IPAddress localIP(192, 168, 0, 150);
const IPAddress gateway(192, 168, 0, 1);
const IPAddress subnet(255, 255, 255, 0);
const IPAddress dns1(192, 168, 0, 1);
const unsigned int localPort = 8931;
const char* ssid = "SaleroboB_5Ghz";
const char* password = "Decollete403";

char packetBuffer[8];
int PNLED_PW = 0, PNLED_WF = 21, PNLED_EM = 10, PNLED_Snd = 20;
unsigned long sec00 = 0;
int64_t sec_Snd = 0;
unsigned long lsec00 = 0;
int64_t msg_CAN_send = 0;
int CAN_ID = 2; //0x002(16進数)
int64_t msg_CAN_recv = 0;
int losttime00 = 0, lostEther = 0;

// 状態管理用のフラグとタイマー
enum WifiState{CONNECTING_DHCP, RUNNING_DHCP, DISCONNECTING_FOR_STATIC, CONNECTING_STATIC, RUNNING_STATIC, RECONNECTING};
WifiState currentState = CONNECTING_DHCP;
unsigned long previousMillis = 0;
const long dotInterval = 500;       
unsigned long stateStartMillis = 0; 
unsigned long disconnectWaitMillis = 0; 
unsigned long reconnectWaitMillis = 0;  

// TWAI を初期化する関数
bool twai_init(){
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(TWAI_TX_PIN, TWAI_RX_PIN, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if(twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK){
    Serial.println("Driver install failed");
    return false;
  }
  if(twai_start() != ESP_OK){
    Serial.println("TWAI start failed");
    twai_driver_uninstall();
    return false;
  }
  Serial.println("TWAI started");
  return true;
}

// CANへの送信処理を行う関数
void CAN_send(){
  twai_status_info_t st;
  twai_get_status_info(&st);
  twai_message_t tx_msg;       
  tx_msg.identifier = CAN_ID;  
  tx_msg.extd = 0;
  tx_msg.flags = TWAI_MSG_FLAG_NONE;
  tx_msg.rtr = 0;
  memcpy(tx_msg.data, &msg_CAN_send, sizeof(int64_t));
  tx_msg.data_length_code = sizeof(int64_t);
  if(twai_transmit(&tx_msg, pdMS_TO_TICKS(1000)) == ESP_OK){ 
    digitalWrite(PNLED_Snd, HIGH); 
    digitalWrite(PNLED_EM, LOW);   
  }else{
    digitalWrite(PNLED_Snd, LOW);  
    digitalWrite(PNLED_EM, HIGH);  
  }
}

// Wi-Fiの接続状態を管理・制御する関数
void manage_wifi_connection(){
  unsigned long currentMillis = millis();
  switch (currentState){
    case CONNECTING_DHCP:
      digitalWrite(PNLED_WF, LOW);
      if(WiFi.status() != WL_CONNECTED){
        if(currentMillis - previousMillis >= dotInterval){
          previousMillis = currentMillis;
          Serial.print(".");
        }
      }else{
        Serial.println("\n[DHCP] Connected");
        Serial.print("[DHCP] IP Address: ");
        Serial.println(WiFi.localIP());
        digitalWrite(PNLED_WF, HIGH); 
        currentState = RUNNING_DHCP;
        stateStartMillis = currentMillis; 
      }
      break;

    case RUNNING_DHCP:
      if(currentMillis - stateStartMillis >= 5000){
        Serial.println("\nSwitching to Static IP.");
        WiFi.disconnect(false, true);
        digitalWrite(PNLED_WF, LOW); 
        disconnectWaitMillis = currentMillis;
        currentState = DISCONNECTING_FOR_STATIC;
      }
      break;

    case DISCONNECTING_FOR_STATIC:
      if(currentMillis - disconnectWaitMillis >= 100){
        WiFi.config(localIP, gateway, subnet, dns1);
        WiFi.begin(ssid, password);
        Serial.print("Connecting via Static IP...");
        currentState = CONNECTING_STATIC;
      }
      break;

    case CONNECTING_STATIC:
      if(WiFi.status() != WL_CONNECTED){
        if(currentMillis - previousMillis >= dotInterval){
          previousMillis = currentMillis;
          Serial.print(".");
        }
      }else{
        Serial.println("\n[Static]Connected");
        Serial.print("[Static] IP Address: ");
        Serial.println(WiFi.localIP()); 
        digitalWrite(PNLED_WF, HIGH); 
        digitalWrite(PNLED_EM, LOW);  
        Udp.begin(localPort);
        currentState = RUNNING_STATIC;
      }
      break;
      
    case RUNNING_STATIC:
      if(WiFi.status() != WL_CONNECTED){
        Serial.println("\n[Warning] WiFi Disconnected! Attempting recovery...");
        digitalWrite(PNLED_WF, LOW);  
        digitalWrite(PNLED_EM, HIGH); 
        WiFi.begin(ssid, password); 
        reconnectWaitMillis = currentMillis;
        currentState = RECONNECTING;
      }
      break;

    case RECONNECTING:
      // ★修正: if-else 構造を整理し、未接続時と接続完了時の処理を明確に分離
      if(WiFi.status() != WL_CONNECTED){
        if(currentMillis - previousMillis >= dotInterval){
          previousMillis = currentMillis;
          Serial.print(".");
        }
        // 10秒経っても繋がらなければ再トライ
        if(currentMillis - reconnectWaitMillis >= 10000){
          Serial.println("\n[Recovery] Retrying WiFi.begin()...");
          WiFi.begin(ssid, password);
          reconnectWaitMillis = currentMillis;
        }
      } else {
        // 完全に接続された時だけここを通る
        Serial.println("\n[Recovery]WiFi Reconnected");
        digitalWrite(PNLED_WF, HIGH); 
        digitalWrite(PNLED_EM, LOW);  
        Udp.begin(localPort); 
        currentState = RUNNING_STATIC;
      }
      break;
  }
}

void setup() {
  pinMode(PNLED_PW, OUTPUT);
  pinMode(PNLED_WF, OUTPUT);
  pinMode(PNLED_Snd, OUTPUT);
  pinMode(PNLED_EM, OUTPUT);
  digitalWrite(PNLED_PW, LOW);
  digitalWrite(PNLED_WF, LOW);
  digitalWrite(PNLED_Snd, LOW);
  digitalWrite(PNLED_EM, LOW);

  Serial.begin(115200);
  if(!twai_init()){
    Serial.println("TWAI init failed at setup");
    digitalWrite(PNLED_PW, LOW); 
    digitalWrite(PNLED_EM, HIGH); 
    uint64_t lastPrint = esp_timer_get_time();
    while(1){
      if(esp_timer_get_time() - lastPrint >= 1000000){ 
        Serial.println("Plz reccomand to restart ESP32.");
        lastPrint = esp_timer_get_time();
      }
    }
  }
  Serial.println("TWAI initialized. ESP32 Boot Success.");
  digitalWrite(PNLED_PW, HIGH); 
  Serial.print("Connecting via DHCP...");
  WiFi.begin(ssid, password);
  stateStartMillis = millis();
}

void loop(){
  manage_wifi_connection();
  if(currentState == RUNNING_STATIC){
    int packetSize = Udp.parsePacket();
    if(packetSize > 0){
      Udp.read((uint8_t *)&msg_CAN_send, sizeof(int64_t)); 
      CAN_send(); 
      sec_Snd = esp_timer_get_time();
    }else if(esp_timer_get_time() - sec_Snd > 1000000){ 
      msg_CAN_send = -1;
      CAN_send();
      sec_Snd = esp_timer_get_time();
    }
  }
}
