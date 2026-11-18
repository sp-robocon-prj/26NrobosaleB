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
#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>
#define W5500_CS 10
#define DATAPIN (9)    //SERIAL-INへ
#define LATCHPIN (3)   //LATCHへ
#define CLOCKPIN (46)  //CLOCKへ
// LED・ボタン関連設定
//LEDPIN
const int LED_A = 8, LED_B = 9, LED_C = 10, LED_D = 6, LED_E = 7, LED_F = 11, LED_G = 12, LED_H = 0;
const int LED_I = 1, LED_J = 13, LED_K = 14, LED_L = 15, LED_M = 2, LED_N = 3, LED_O = 4, LED_P = 5;
//ボタンpin
const int SW_A = 7, SW_B = 15, SW_C = 16, SW_D = 17, SW_E = 18, SW_F = 8, SW_G = 14, SW_H = 21;
const int SW_I = 47, SW_J = 48, SW_K = 45, SW_L = 38, SW_M = 40, SW_N = 42;
//割り込み
void Gain(void);
void Arm_o(void);
void Arm_c(void);
void Catapult(void);
void Storage(void);
void Katapa_souten_poll(void);
void Belcon(void);
void Roller(void);
void Pa_Grafh(void);
void Pa_GrafhReset(void);
void Uproller(void);
void Downroller(void);
void Pa_Grafh_speedup(void);
void Pa_Grafh_down(void);
void Pa_GrafhReset(void);

//変数
int64_t data = 0;
int c = 1;
int x, y, r, k;
int x_min, y_min, r_min, k_min, x_max, y_max, r_max, k_max;
volatile int em0 = 0, arm_o = 0, arm_c = 0, catapult_air = 0, storage = 0, roller = 0, stop_stick = 0;
int BLDC_x = 127, BLDC_y = 127, BLDC_r = 127, BLDC_k = 127;
volatile int Servo1 = 1500, Servo2 = 127, Servo3 = 0, Servo4 = 0, Servo5 = 0;
volatile int souten_state = 0;       //カタパルト装填の現在状態(0=解除, 1=装填)
int souten_rawLevel = HIGH;          //SW_Fの前回読み取りレベル
int souten_stableLevel = HIGH;       //30ms安定確定済みのレベル
unsigned long souten_changeTime = 0; //レベルが最後に変化した時刻
volatile int solenoid = 0;
volatile int joysti_min = 0, joysti_max = 255;
volatile int grafh_speedup = 0, grafh_down = 0, grafhReset = 0;
int grafh_speedupLevel = HIGH, grafh_downLevel = HIGH;
unsigned long grafh_speedup_SWtime = 0, grafh_down_SWtime = 0;
volatile int belcon = 0;

//ピン番号
const int gain_pin = SW_A, gain_LED = LED_A;                       //ゲイン調整 SW_A
const int arm_o_pin = SW_B, arm_o_LED = LED_B;                     //吉成アームo
const int arm_c_pin = SW_D, arm_c_LED = LED_D;                     //吉成アームc
//const int catapult_pin = SW_C, catapult_LED = LED_C;               //カタパルト（エアーシリンダー）
const int storage_pin = SW_E, storage_LED = LED_E;                 //ロジャー格納
const int katapa_souten_pin = SW_F, katapa_souten_LED = LED_F;     //カタパルト装填 SW_F
//const int Pa_Grafh_pin = SW_J, Pa_Grafh_LED = LED_J;
//const int Pa_GrafhReset_pin = SW_G, Pa_GrafhReset_LED = LED_G;               //パンタグラフ
const int Pa_Grafh_speedup_pin = SW_G, Pa_Grafh_speedup_LED = LED_G;
const int Pa_Grafh_down_pin = SW_J, Pa_Grafh_down_LED = LED_J;
const int Pa_GrafhReset_pin = SW_L, Pa_GrafhReset_LED = LED_L;               //パンタグラフ

const int x_joysti = 5, y_joysti = 6, r_joysti = 1, k_joysti = 2;  //ジョイスティック
const int Belcon_pin = SW_C, Belcon_LED = LED_C;                   //ベルトコンベア
const int roller_pin = SW_H, roller_LED = LED_H;                   //ローラー
const int Uproller_pin = SW_K, Uproller_LED = LED_K;             //アップローラー
const int Downroller_pin = SW_I, Downroller_LED = LED_I;         //ダウンローラー
const int W5500_disConnect = LED_O;                                //ケーブル接続確認

byte mac[] = { 0x44, 0x3F, 0xCE, 0x00, 0x48, 0x24 };
IPAddress localIP(192, 168, 0, 44);
IPAddress robotIP(192, 168, 0, 150);
const IPAddress gateway(192, 168, 0, 1);  // gatewayのIPアドレス
const IPAddress subnet(255, 255, 255, 0); // サブネットマスク
const IPAddress dns1(192,168,0,1);
const unsigned int localPort = 8931;
const unsigned int robotPort = 8931;
EthernetUDP Udp;

// 使用するソケット番号（W5500は0〜7の計8個）
const uint8_t TARGET_SOCKET = 0;

//チャタリング防止時間
unsigned long now_time = 0;
unsigned long now_time1 = 0;
unsigned long now_time2 = 0;
unsigned long now_time3 = 0;
unsigned long now_time4 = 0;
unsigned long now_time5 = 0;
unsigned long now_time6 = 0;
unsigned long now_time7 = 0;
unsigned long now_time8 = 0;
unsigned long now_time9 = 0;
unsigned long now_time10 = 0;
unsigned long now_time11 = 0;
unsigned long now_time12 = 0;
unsigned long now_time13 = 0;
unsigned long now_time14 = 0;
unsigned long now_time15 = 0;
unsigned long debounceDelay = 200000;      // チャタリング防止時間（μs）
unsigned long debounceDelay1 = 2000000;    // チャタリング防止時間（μs）
unsigned long debounceDelay2 = 100000;    // チャタリング防止時間（μs）
unsigned long katapaDebounce = 30000;      // カタパルト装填(SW_F)専用チャタリング防止時間（μs）※連打対応のため30ms
unsigned int grafhmillis = 50000;          // パンタグラフデバウンス時間50msをマイクロ秒（μs）で定義
unsigned int ChangeREmillis = 1000000;     // パンタグラフ自動OFFにする時間1秒をマイクロ秒（μs）で定義
volatile bool grafhReset_timer_active = false; // パンタグラフリセットタイマー作動フラグ
//LED出力
volatile int32_t LEDdata = 0;
void LEDOUT(byte dataPin, byte clockPin, byte nbits, uint32_t val) {
  digitalWrite(LATCHPIN, LOW);  //送信開始
  for (int i = nbits - 1; i >= 0; i--) {
    digitalWrite(dataPin, !!(val & (1L << i)));
    digitalWrite(clockPin, HIGH);
    digitalWrite(clockPin, LOW);
  }
  digitalWrite(LATCHPIN, HIGH);  // 送信終了
}

void setup() {
  Serial.begin(115200);
  //LAN設定
  SPI.begin(12, 13, 11, W5500_CS);  //PIN(SCK, MISO, MOSI, CS)
  SPI.setFrequency(20000000);       // 20MHz に設定 (配線長やノイズに応じて 14M〜40MHz 程度で調整)
  Ethernet.init(W5500_CS);
  Ethernet.begin(mac, localIP, dns1, gateway, subnet);
  Serial.print("IP : ");
  Serial.println(Ethernet.localIP());
  Udp.begin(localPort);
  Serial.println("UDPSender/Start");
  //ピン設定
  pinMode(DATAPIN, OUTPUT);
  pinMode(LATCHPIN, OUTPUT);
  pinMode(CLOCKPIN, OUTPUT);
  pinMode(gain_pin, INPUT_PULLUP);
  pinMode(arm_o_pin, INPUT_PULLUP);
  pinMode(arm_c_pin, INPUT_PULLUP);
  //pinMode(catapult_pin, INPUT_PULLUP);
  pinMode(storage_pin, INPUT_PULLUP);
  pinMode(katapa_souten_pin, INPUT_PULLUP);
  pinMode(Belcon_pin, INPUT_PULLUP);
  pinMode(roller_pin, INPUT_PULLUP);
  pinMode(Uproller_pin, INPUT_PULLUP);
  pinMode(Downroller_pin, INPUT_PULLUP);
  //pinMode(Pa_Grafh_pin, INPUT_PULLUP);
  //pinMode(Pa_GrafhReset_pin, INPUT_PULLUP);
  pinMode(Pa_Grafh_speedup_pin, INPUT_PULLUP);
  pinMode(Pa_Grafh_down_pin, INPUT_PULLUP);
  pinMode(Pa_GrafhReset_pin, INPUT_PULLUP);
  y = analogRead(y_joysti);  //足回り前後指示値
  x = analogRead(x_joysti);  //足回り左右指示値
  r = analogRead(r_joysti);  //足回り回転指示値
  k = analogRead(k_joysti);
  //k = analogRead(); //余りもの
  x_min = x - 200;
  y_min = y - 200;
  r_min = r - 200;
  k_min = k - 200;  //各スティックのゼロ点調整(数値小)
  x_max = x + 200;
  y_max = y + 200;
  r_max = r + 200;
  k_max = k + 200;  //各スティックのゼロ点調整(数値大)
  attachInterrupt(gain_pin, Gain, FALLING);
  attachInterrupt(arm_o_pin, Arm_o, FALLING);
  attachInterrupt(arm_c_pin, Arm_c, FALLING);
  //attachInterrupt(catapult_pin, Catapult, FALLING);
  attachInterrupt(storage_pin, Storage, FALLING);
  //カタパルト装填(SW_F)はノイズ対策のため割り込みを使わずループ内でポーリングする
  //attachInterrupt(Pa_Grafh_pin, Pa_Grafh, FALLING);
  //attachInterrupt(Pa_GrafhReset_pin, Pa_GrafhReset, FALLING);
  //attachInterrupt(Pa_Grafh_speedup_pin, Pa_Grafh_speedup, FALLING); // ポーリング式のため割り込み不要
  //attachInterrupt(Pa_Grafh_down_pin, Pa_Grafh_down, FALLING);       // ポーリング式のため割り込み不要
  attachInterrupt(Pa_GrafhReset_pin, Pa_GrafhReset, FALLING);
  attachInterrupt(Belcon_pin, Belcon, FALLING);
  attachInterrupt(roller_pin, Roller, FALLING);
  attachInterrupt(Uproller_pin, Uproller, FALLING);
  attachInterrupt(Downroller_pin, Downroller, FALLING);
}

void loop() {
  if (Ethernet.linkStatus() == LinkOFF) {
    Serial.println("Cable disconnected");
    bitClear(LEDdata, W5500_disConnect);
  } else {
    bitSet(LEDdata, W5500_disConnect);
  }

  Katapa_souten_poll();  //カタパルト装填(SW_F)の状態更新(ポーリング)
  Pa_Grafh_speedup();
  Pa_Grafh_down();


  //  左スティック左右 BLDC_x
  int x = analogRead(x_joysti);  //足回り前後指示値
  if (x <= x_min) {              //yが1961未満のとき
    BLDC_x = map(x, 240, x_min, joysti_min, 126);
    BLDC_x = constrain(BLDC_x, joysti_min, 126);
  } else if (x_max <= x) {  //yが2059より大きいとき
    BLDC_x = map(x, x_max, 3000, 128, joysti_max);
    BLDC_x = constrain(BLDC_x, 128, joysti_max);
  } else {
    BLDC_x = 127;
  }
  //  左スティック前後 BLDC_y
  int y = analogRead(y_joysti);  //足回り前後指示値
  if (y <= y_min) {              //yが1961未満のとき
    BLDC_y = map(y, 240, y_min, joysti_min, 126);
    BLDC_y = constrain(BLDC_y, joysti_min, 126);
  } else if (y_max <= y) {  //yが2059より大きいとき
    BLDC_y = map(y, y_max, 3000, 128, joysti_max);
    BLDC_y = constrain(BLDC_y, 128, joysti_max);
  } else {
    BLDC_y = 127;
  }
  //  右スティック左右 BLDC_r

  int r = analogRead(r_joysti);  //足回り回転指示値
  if (r <= r_min) {              //rが1961未満のとき
    BLDC_r = map(r, 240, r_min, joysti_min, 126);
    BLDC_r = constrain(BLDC_r, joysti_min, 126);
  } else if (r_max <= r) {  //rが2059より大きいとき
    BLDC_r = map(r, r_max, 3000, 128, joysti_max);
    BLDC_r = constrain(BLDC_r, 128, joysti_max);
  } else {
    BLDC_r = 127;
  }
    //  右スティック前後 BLDC_k

  int k = analogRead(k_joysti);  //足回り前後指示値

  if (k <= k_min) {  //yが1961未満のとき
    BLDC_k = map(k, 240, k_min, 56, 126);
    BLDC_k = constrain(BLDC_k, 0, 126);
  } else if (k_max <= k) {  //yが2059より大きいとき
    BLDC_k = map(k, k_max, 3000, 128, 178);
    BLDC_k = constrain(BLDC_k, 128, 255);
  } else {
    BLDC_k = 127;
  }

  //  ロジャー格納　自動停止
  if ((storage == 1 or storage == 3) and (esp_timer_get_time() - now_time4) > debounceDelay1) {
    storage = (storage == 1) ? 2 : 0;
    Servo2 = 127;
    bitClear(LEDdata, storage_LED);
  }

    //パンタグラフリセットボタン自動OFF
  if (grafhReset_timer_active && (esp_timer_get_time() - now_time12) > ChangeREmillis) {
    grafhReset = 0;
    bitClear(LEDdata, Pa_GrafhReset_LED);
    grafhReset_timer_active = false;
  }

  //  WIFI(UDP)送信メッセージ生成(19桁)
  LEDOUT(DATAPIN, CLOCKPIN, 16, LEDdata);
  if (c == 1) {
    data = c + BLDC_r * 10 + BLDC_y * 10000LL + BLDC_x * 10000000LL + Servo1 * 10000000000LL + solenoid * 100000000000000LL;  //右から順に挿入 //現在17桁
  } else if (c == 2) {
    data = c + BLDC_k * 10 + Servo2 * 10000LL + Servo4 * 10000000LL + Servo5 * 10000000000LL;
  } else if (c == 3) {
    data = c + Servo3 * 10;
  } else if (c == 4) {
    data = c +  0* 10 + grafh_speedup * 100 + grafh_down * 1000 + grafhReset * 10000;
  }
  // 旧タイマー処理（grafhResetの自動OFFは上でChangeREmillisにより処理済み、now_time13はDownroller用のためコメントアウト）
  /*
  if((esp_timer_get_time() - now_time13) > 1000000) {
    grafh = 0;
    bitClear(LEDdata, Pa_Grafh_LED);
  }
  if((esp_timer_get_time() - now_time14 ) > 1000000) {
    grafhReset = 0;
    bitClear(LEDdata, Pa_GrafhReset_LED);
  }
  */
  Udp.beginPacket(robotIP, robotPort);
  //Serial.print("\nbeginPacket.");
  Udp.write((uint8_t*)&data, 8);
  Udp.endPacket();
  /*
    Serial.print("endPacket.");
    Serial.print("\nSend: ");
    Serial.println(data);
*/
  c++;
  if (c == 5) {
    c = 1;
  }
}


//割り込み(ボタン)
void IRAM_ATTR Gain(void) {                                              //ゲイン調整
  if (em0 == 0 and (esp_timer_get_time() - now_time) > debounceDelay) {  //ON SW_D
    em0 = 1;
    bitSet(LEDdata, gain_LED);
    now_time = esp_timer_get_time();
    joysti_min = 100;                                                           //76
    joysti_max = 154;                                                           //178
  } else if (em0 == 1 and (esp_timer_get_time() - now_time) > debounceDelay) {  //OFF SW_D
    em0 = 0;
    bitClear(LEDdata, gain_LED);
    now_time = esp_timer_get_time();
    joysti_min = 0;
    joysti_max = 255;
  }
}

void IRAM_ATTR Arm_o(void) {  //吉成アームopen
  if (arm_o == 0 and (esp_timer_get_time() - now_time1) > debounceDelay) {
    bitSet(LEDdata, arm_o_LED);
    arm_o = 1;
    Servo1 = 1600;
    now_time1 = esp_timer_get_time();
  } else if (arm_o == 1 and (esp_timer_get_time() - now_time1) > debounceDelay) {
    bitClear(LEDdata, arm_o_LED);
    arm_o = 0;
    Servo1 = 1500;

    now_time1 = esp_timer_get_time();
  }

  if (arm_c == 1 and arm_o == 1) {
    arm_c = 0;
    arm_o = 0;
    bitClear(LEDdata, arm_c_LED);
    bitClear(LEDdata, arm_o_LED);
    Servo1 = 1500;
  }
}

void IRAM_ATTR Arm_c(void) {  //吉成アームclose
  if (arm_c == 0 and (esp_timer_get_time() - now_time2) > debounceDelay) {
    bitSet(LEDdata, arm_c_LED);
    arm_c = 1;
    Servo1 = 1400;
    now_time2 = esp_timer_get_time();
  } else if (arm_c == 1 and (esp_timer_get_time() - now_time2) > debounceDelay) {
    bitClear(LEDdata, arm_c_LED);
    arm_c = 0;
    Servo1 = 1500;
    now_time2 = esp_timer_get_time();
  }
  if (arm_c == 1 and arm_o == 1) {
    arm_c = 0;
    arm_o = 0;
    bitClear(LEDdata, arm_c_LED);
    bitClear(LEDdata, arm_o_LED);
    Servo1 = 1500;
  }
}

/*
void IRAM_ATTR Catapult(void) {                                                    //カタパルト（エアーシリンダー）
  if (catapult_air == 0 and (esp_timer_get_time() - now_time3) > debounceDelay) {  //ON SW_C
    catapult_air = 1;
    bitSet(LEDdata, catapult_LED);
    now_time3 = esp_timer_get_time();
    solenoid = 127;                                                                       //76
  } else if (catapult_air == 1 and (esp_timer_get_time() - now_time3) > debounceDelay) {  //OFF SW_C
    catapult_air = 0;
    bitClear(LEDdata, catapult_LED);
    now_time3 = esp_timer_get_time();
    solenoid = 0;
  }
}
*/

void IRAM_ATTR Storage(void) {  //空転機構
  if (storage == 0 and (esp_timer_get_time() - now_time4) > debounceDelay) {
    storage = 1;
    bitSet(LEDdata, storage_LED);
    Servo2 = 159;  //127+32
    now_time4 = esp_timer_get_time();
  } else if (storage == 2 and (esp_timer_get_time() - now_time4) > debounceDelay) {
    storage = 3;
    bitSet(LEDdata, storage_LED);
    Servo2 = 95;  //127-32

    now_time4 = esp_timer_get_time();
  }
}
/*
void IRAM_ATTR Pa_Grafh(void) {  //パンタグラフ
  if (grafh == 0 and (esp_timer_get_time() - now_time13) > debounceDelay) {
    grafh = 1;
    bitSet(LEDdata, Pa_Grafh_LED);
    now_time13 = esp_timer_get_time();
  }
}
*/
void Pa_Grafh_speedup(void) {  //パンタグラフ速上昇
  int level01 = digitalRead(Pa_Grafh_speedup_pin);
  unsigned long now_us01 = esp_timer_get_time();
  if (level01 != grafh_speedupLevel && (now_us01 - grafh_speedup_SWtime) > grafhmillis) {
    grafh_speedup_SWtime = now_us01;  //レベルが変化してから50ms経過したので確定
    grafh_speedupLevel = level01;             //50ms安定したので確定
    if (level01 == LOW) {                     //押している(装填)
      grafh_speedup = 1;
      bitSet(LEDdata, Pa_Grafh_speedup_LED);
    } else {                                //離した(解除)
      grafh_speedup = 0;
      bitClear(LEDdata, Pa_Grafh_speedup_LED);
    }
  }
}

void Pa_Grafh_down(void) {  //パンタグラフ小下降
  int level02 = digitalRead(Pa_Grafh_down_pin);
  unsigned long now_us02 = esp_timer_get_time();
  if (level02 != grafh_downLevel && (now_us02 - grafh_down_SWtime) > grafhmillis) {
    grafh_down_SWtime = now_us02;  //レベルが変化してから50ms経過したので確定
    grafh_downLevel = level02;             //50ms安定したので確定
    if (level02 == LOW) {                     //押している(装填)
      grafh_down = 1;
      bitSet(LEDdata, Pa_Grafh_down_LED);
    } else {                                //離した(解除)
      grafh_down = 0;
      bitClear(LEDdata, Pa_Grafh_down_LED);
    }
  }
}

void IRAM_ATTR Pa_GrafhReset(void) {  //パンタグラフリセット
  if (grafhReset == 0 and (esp_timer_get_time() - now_time9) > debounceDelay) {
    grafhReset = 1;
    bitSet(LEDdata, Pa_GrafhReset_LED);
    grafhReset_timer_active = true;
    now_time9 = esp_timer_get_time();
    now_time12 = esp_timer_get_time();
  } else if (grafhReset == 1 and (esp_timer_get_time() - now_time9) > debounceDelay) {
    grafhReset = 0;
    bitClear(LEDdata, Pa_GrafhReset_LED);
    now_time9 = esp_timer_get_time();
    now_time12 = esp_timer_get_time();
  }
}
void Katapa_souten_poll(void) {                                                     //カタパルト装填 SW_F(ポーリング式)
  //レベル確認型デバウンス:変化が30ms安定し続けた時だけ状態を確定する
  //→幅30ms未満のグリッチ(EMI/スイッチ劣化)では絶対に状態が変わらないため
  //  「ノイズを拾って装填したままスタック」が起きない
  int level = digitalRead(katapa_souten_pin);
  unsigned long now_us = esp_timer_get_time();
  if (level != souten_stableLevel && (now_us - souten_changeTime) > katapaDebounce) {
    souten_changeTime = now_us;  //レベルが変化してから30ms経過したので確定
    souten_stableLevel = level;             //30ms安定したので確定
    if (level == LOW) {                     //押している(装填)
      souten_state = 1;
      Servo4 = 40;
      bitSet(LEDdata, katapa_souten_LED);
    } else {                                //離した(解除)
      souten_state = 0;
      Servo4 = 0;
      bitClear(LEDdata, katapa_souten_LED);
    }
  }
}




void IRAM_ATTR Belcon(void) {  //ベルコン
  if (belcon == 0 and (esp_timer_get_time() - now_time8) > debounceDelay) {
    belcon = 1;
    Servo3 = 210;
    bitSet(LEDdata, Belcon_LED);
    now_time8 = esp_timer_get_time();
  } else if (belcon == 1 and (esp_timer_get_time() - now_time8) > debounceDelay) {
    belcon = 0;
    Servo3 = 0;
    now_time8 = esp_timer_get_time();
    bitClear(LEDdata, Belcon_LED);
  }
}
void IRAM_ATTR Roller(void) {
  if (roller == 0 and (esp_timer_get_time() - now_time10) > debounceDelay) {
    roller = 1;
    Servo5 = 16500;
    now_time10 = esp_timer_get_time();
    bitSet(LEDdata, roller_LED);
  } else if (roller == 1 and (esp_timer_get_time() - now_time10) > debounceDelay) {
    roller = 0;
    Servo5 = 0;
    now_time10 = esp_timer_get_time();
    bitClear(LEDdata, roller_LED);
    bitClear(LEDdata, Uproller_LED);
    bitClear(LEDdata, Downroller_LED);
  }
}
void IRAM_ATTR Uproller(void) {
  if ((esp_timer_get_time() - now_time11) > debounceDelay2) {
    Servo5 += 350;
    now_time11 = esp_timer_get_time();
    bitSet(LEDdata, Uproller_LED);
    bitClear(LEDdata, Downroller_LED);
  }
}
void IRAM_ATTR Downroller(void) {
  if ((esp_timer_get_time() - now_time13) > debounceDelay2) {
    Servo5 -= 350;
    if(Servo5 < 0) Servo5 = 0;
    now_time13 = esp_timer_get_time();
    bitSet(LEDdata, Downroller_LED);
    bitClear(LEDdata, Uproller_LED);
  }
}
