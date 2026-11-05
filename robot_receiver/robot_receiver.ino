// ESP32 robot receiver, Arduino-ESP32 3.x. Pins preserved from user's sketch.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#define ENA 33
#define IN1 25
#define IN2 26
#define IN3 27
#define IN4 14
#define ENB 12
const uint8_t CHANNEL=1;
// Original W used IN1/IN3 LOW and IN2/IN4 HIGH. Keep that polarity.
// Change ONLY the affected sign if a physical wheel runs backward.
const int LEFT_POLARITY=-1, RIGHT_POLARITY=-1;
const int MAX_PWM=255;
const uint32_t TIMEOUT_MS=300, MAGIC=0x52425431;
struct __attribute__((packed)) Packet {uint32_t magic,session,sequence; int16_t left,right;};
static_assert(sizeof(Packet)==16,"Packet size");
portMUX_TYPE guard=portMUX_INITIALIZER_UNLOCKED;
Packet command={}; uint32_t receivedAt=0; bool haveCommand=false;
uint8_t senderMac[6]={}; bool senderBound=false;
bool ready=false;
void onReceive(const esp_now_recv_info_t* info,const uint8_t* data,int len) {
  if(!info || len!=sizeof(Packet))return;
  Packet p;memcpy(&p,data,sizeof(p));
  if(p.magic!=MAGIC || p.left < -MAX_PWM || p.left > MAX_PWM ||
     p.right < -MAX_PWM || p.right > MAX_PWM)return;
  portENTER_CRITICAL(&guard);
  // First STOP packet binds sender until robot reboot. No motion establishes a session.
  bool sourceOK=!senderBound || memcmp(senderMac,info->src_addr,6)==0;
  bool newSession=!haveCommand || p.session!=command.session;
  bool orderOK=newSession ? (p.left==0 && p.right==0) : ((int32_t)(p.sequence-command.sequence)>0);
  if(sourceOK && orderOK) {
    if(!senderBound) {memcpy(senderMac,info->src_addr,6);senderBound=true;}
    command=p;receivedAt=millis();haveCommand=true;
  }
  portEXIT_CRITICAL(&guard);
}
int previousLeft=0, previousRight=0;
void wheel(int pwmPin,int a,int b,int value,int polarity,int &previous) {
  value=constrain(value,-MAX_PWM,MAX_PWM)*polarity;
  if(value==previous) return;  // Hardware PWM continues without rewriting.
  int oldDirection=(previous>0)-(previous<0);
  int newDirection=(value>0)-(value<0);
  if(newDirection!=oldDirection) {
    ledcWrite(pwmPin,0);
    digitalWrite(a,LOW);digitalWrite(b,LOW);
    if(oldDirection!=0 && newDirection!=0) delayMicroseconds(100);
    digitalWrite(a,value>0 ? HIGH:LOW);
    digitalWrite(b,value<0 ? HIGH:LOW);
  }
  ledcWrite(pwmPin,abs(value));
  previous=value;
}
void setup() {
  Serial.begin(115200);
  pinMode(ENA,OUTPUT);pinMode(ENB,OUTPUT);digitalWrite(ENA,LOW);digitalWrite(ENB,LOW);
  pinMode(IN1,OUTPUT);pinMode(IN2,OUTPUT);pinMode(IN3,OUTPUT);pinMode(IN4,OUTPUT);
  digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);digitalWrite(IN3,LOW);digitalWrite(IN4,LOW);
  if(!ledcAttach(ENA,1000,8)||!ledcAttach(ENB,1000,8)) {Serial.println("ERR PWM");return;}
  ledcWrite(ENA,0);ledcWrite(ENB,0);
  WiFi.mode(WIFI_STA);WiFi.setSleep(false);
  if(esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE)!=ESP_OK || esp_now_init()!=ESP_OK) {
    Serial.println("ERR ESP-NOW");return;
  }
  if(esp_now_register_recv_cb(onReceive)!=ESP_OK) {Serial.println("ERR CALLBACK");return;}
  Serial.print("Robot MAC: ");Serial.println(WiFi.macAddress());
  Serial.println("FOLLOW_V1 ready; waiting for STOP handshake.");ready=true;
}
void loop() {
  if(!ready) {delay(10);return;}
  Packet p;uint32_t stamp;bool valid;
  portENTER_CRITICAL(&guard);p=command;stamp=receivedAt;valid=haveCommand;portEXIT_CRITICAL(&guard);
  if(!valid || millis()-stamp>TIMEOUT_MS) {p.left=0;p.right=0;}
  wheel(ENA,IN1,IN2,p.left,LEFT_POLARITY,previousLeft);
  wheel(ENB,IN3,IN4,p.right,RIGHT_POLARITY,previousRight);
  delay(5);
}
