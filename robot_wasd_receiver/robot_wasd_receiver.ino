       // ESP32 robot receiver, Arduino-ESP32 3.x. Pins preserved from user's sketch.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "protocol.h"
#include "gripper.h"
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
const uint32_t TIMEOUT_MS=300, WHEEL_SETTLE_MS=250, STATUS_INTERVAL_MS=100;
portMUX_TYPE guard=portMUX_INITIALIZER_UNLOCKED;
Packet command={}; uint32_t receivedAt=0; bool haveCommand=false;
uint8_t senderMac[6]={}; bool senderBound=false;
bool ready=false;

uint32_t activeSession=0, lastRequest=0, lastManualSequence=0, lastWheelMotion=0, lastStatusAt=0;
Result result=NO_RESULT;

void onReceive(const esp_now_recv_info_t* info,const uint8_t* data,int len) {
  if(!info || len!=sizeof(Packet))return;
  Packet p;memcpy(&p,data,sizeof(p));
  if(p.magic!=MAGIC || p.action>MANUAL)return;
  if(p.action==DRIVE){
    if(p.request!=0 || p.left < -MAX_PWM || p.left > MAX_PWM ||
       p.right < -MAX_PWM || p.right > MAX_PWM)return;
  }else if(p.action==PREPARE || p.action==PICKUP){
    if(p.left!=0 || p.right!=0 || p.request==0)return;
  }else{
    if(p.request==0 || p.left<CMD_GRIP || p.left>CMD_LIFT_DOWN)return;
    bool liftCommand=p.left==CMD_LIFT_UP || p.left==CMD_LIFT_DOWN;
    if((liftCommand && (p.right<10 || p.right>5000)) || (!liftCommand && p.right!=0))return;
  }
  bool wheelsStopped=p.action==DRIVE ? (p.left==0 && p.right==0) : true;

  portENTER_CRITICAL(&guard);
  // Sesi baru hanya bisa dibuka oleh paket stop dari transmitter yang sama.
  bool sourceOK=!senderBound || memcmp(senderMac,info->src_addr,6)==0;
  bool newSession=!haveCommand || p.session!=command.session;
  bool orderOK=newSession ? (p.action==DRIVE && wheelsStopped) :
    ((int32_t)(p.sequence-command.sequence)>0);
  if(sourceOK && orderOK) {
    if(!senderBound) {memcpy(senderMac,info->src_addr,6);senderBound=true;}
    command=p;receivedAt=millis();haveCommand=true;
  }
  portEXIT_CRITICAL(&guard);
}

void sendStatus(const uint8_t *mac) {
  if(!esp_now_is_peer_exist(mac)){
    esp_now_peer_info_t peer={};
    memcpy(peer.peer_addr,mac,6);
    peer.channel=CHANNEL;
    peer.ifidx=WIFI_IF_STA;
    if(esp_now_add_peer(&peer)!=ESP_OK)return;
  }
  StatusPacket status={MAGIC,activeSession,lastRequest,gripper::pickupStatus(),gripper::readyForPickup()};
  esp_now_send(mac,reinterpret_cast<const uint8_t*>(&status),sizeof(status));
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
  if(!gripper::begin()){Serial.println("ERR PWM GRIPPER");return;}
  WiFi.mode(WIFI_STA);WiFi.setSleep(false);
  if(esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE)!=ESP_OK || esp_now_init()!=ESP_OK) {
    Serial.println("ERR ESP-NOW");return;
  }
  if(esp_now_register_recv_cb(onReceive)!=ESP_OK) {Serial.println("ERR CALLBACK");return;}
  Serial.print("Robot MAC: ");Serial.println(WiFi.macAddress());
  Serial.println("FOLLOW_V2 siap. Pastikan posisi ambil, lalu tekan B di Python.");
  ready=true;
}
void loop() {
  if(!ready) {delay(10);return;}
  Packet p;uint32_t stamp;bool valid;uint8_t mac[6];
  portENTER_CRITICAL(&guard);
  p=command;stamp=receivedAt;valid=haveCommand;memcpy(mac,senderMac,6);
  portEXIT_CRITICAL(&guard);
  uint32_t now=millis();
  bool fresh=valid && now-stamp<=TIMEOUT_MS;

  // STOP, kehilangan radio, dan pergantian sesi menghentikan pickup.
  bool interrupted=result==RUNNING &&
    (!fresh || p.session!=activeSession || p.action!=PICKUP || p.request!=lastRequest);
  if(interrupted){
    gripper::abortPickup();
    result=ABORTED;
  }
  if(valid && activeSession!=p.session){
    activeSession=p.session;lastRequest=0;lastManualSequence=0;result=NO_RESULT;
  }

  bool drive=fresh && p.action==DRIVE && !interrupted &&
    !gripper::active() && !gripper::moving();
  wheel(ENA,IN1,IN2,drive?p.left:0,LEFT_POLARITY,previousLeft);
  wheel(ENB,IN3,IN4,drive?p.right:0,RIGHT_POLARITY,previousRight);
  if(previousLeft || previousRight)lastWheelMotion=now;

  gripper::pollSerial(!previousLeft && !previousRight && !gripper::active() &&
    (!fresh || p.action==DRIVE));
  if(result==RUNNING && !gripper::active())result=ABORTED; // STOP melalui USB robot.
  gripper::update();
  if(result==RUNNING && !gripper::active()){
    result=gripper::readyForPickup()?DONE:ABORTED;
  }
  if(fresh && !interrupted && p.action==MANUAL && p.sequence!=lastManualSequence &&
     !gripper::active() && !gripper::moving() && now-lastWheelMotion>=WHEEL_SETTLE_MS){
    lastManualSequence=p.sequence;
    gripper::remoteCommand((ManualCommand)p.left,p.right);
  }
  if(fresh && !interrupted && (p.action==PREPARE || p.action==PICKUP) &&
     p.request!=lastRequest && result!=RUNNING &&
     now-lastWheelMotion>=WHEEL_SETTLE_MS){
    lastRequest=p.request;
    if(p.action==PREPARE)result=gripper::confirmPickupPosition()?DONE:REJECTED;
    else result=gripper::startPickup()?RUNNING:REJECTED;
  }
  if(valid && now-lastStatusAt>=STATUS_INTERVAL_MS){
    lastStatusAt=now;
    sendStatus(mac);
  }
  delay(5);
}
