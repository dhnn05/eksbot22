// ESP32 robot receiver, Arduino-ESP32 3.x. 4 servos, updated encoders.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include "wheel_speed.h"
#include "protocol.h"
#include "gripper.h"
#include "encoder.h"
#define ENA 33
#define IN1 25
#define IN2 26
#define IN3 27
#define IN4 14
#define ENB 12
const uint8_t CHANNEL=1;
// ENB drives the physical left wheel, ENA drives the right wheel.
const int LEFT_POLARITY=-1, RIGHT_POLARITY=1;
const int MAX_PWM=255;
const uint32_t TIMEOUT_MS=300, WHEEL_SETTLE_MS=250, STATUS_INTERVAL_MS=20;
const uint32_t MANUAL_LIFT_LIMIT_MS=3750;
portMUX_TYPE guard=portMUX_INITIALIZER_UNLOCKED;
Packet command={}; uint32_t receivedAt=0; bool haveCommand=false;
uint8_t senderMac[6]={}; bool senderBound=false;
bool ready=false;

uint32_t activeSession=0, lastRequest=0, lastWheelMotion=0, lastStatusAt=0;
Result result=NO_RESULT;
Action activeAction=DRIVE;
uint32_t bootId=0;
int regulatedLeft=0,regulatedRight=0;
bool velocityWasActive=false;

void onReceive(const esp_now_recv_info_t* info,const uint8_t* data,int len) {
  if(!info || len!=sizeof(Packet))return;
  Packet p;memcpy(&p,data,sizeof(p));
  if(p.magic!=MAGIC || p.action>DOOR_CLOSE)return;
  bool wheelsStopped=p.left==0 && p.right==0;
  if(p.action==VELOCITY){
    if(p.request || abs(p.left)>12000 || abs(p.right)>12000 ||
       abs(p.ffLeft)>wheelSpeed::PWM_LIMIT || abs(p.ffRight)>wheelSpeed::PWM_LIMIT)return;
  }else{
    if(p.ffLeft || p.ffRight)return;
    if(p.action==DRIVE){
      if(p.request || abs(p.left)>MAX_PWM || abs(p.right)>MAX_PWM)return;
    }else if(!wheelsStopped || !p.request)return;
  }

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

int previousLeft=0, previousRight=0;
void sendStatus(const uint8_t *mac) {
  if(!esp_now_is_peer_exist(mac)){
    esp_now_peer_info_t peer={};
    memcpy(peer.peer_addr,mac,6);
    peer.channel=CHANNEL;
    peer.ifidx=WIFI_IF_STA;
    if(esp_now_add_peer(&peer)!=ESP_OK)return;
  }
  StatusPacket status={MAGIC,activeSession,lastRequest,(uint8_t)result,(uint8_t)gripper::readyForPickup(),
    encoder::left(),encoder::right(),millis(),bootId,encoder::epoch,(uint16_t)gripper::axes[gripper::CAM].target,
    (uint16_t)gripper::axes[gripper::DOOR].pulse,
    (uint16_t)(gripper::axes[gripper::GRIP].enabled?gripper::axes[gripper::GRIP].pulse:0),
    (uint16_t)(gripper::axes[gripper::ARM].enabled?gripper::axes[gripper::ARM].pulse:0),
    (int16_t)(previousLeft*LEFT_POLARITY),(int16_t)(previousRight*RIGHT_POLARITY),
    (uint8_t)gripper::pickupState,gripper::liftState};
  esp_now_send(mac,reinterpret_cast<const uint8_t*>(&status),sizeof(status));
}
bool startAction(Action action) {
  if(action==CAM_UP || action==CAM_DOWN)
    return !gripper::active() && gripper::nudgeCamera(action==CAM_UP?1:-1);
  if(gripper::active() || gripper::moving())return false;
  switch(action){
    case PREPARE:return gripper::confirmPickupPosition();
    case PICKUP:return gripper::startPickup();
    case LIFT_UP:gripper::liftTimed(1,MANUAL_LIFT_LIMIT_MS);return true;
    case LIFT_DOWN:gripper::liftTimed(-1,MANUAL_LIFT_LIMIT_MS);return true;
    case GRIP_CLOSE:gripper::preset(gripper::GRIP,true);return true;
    case GRIP_OPEN:gripper::preset(gripper::GRIP,false);return true;
    case ARM_TO_FRONT:gripper::preset(gripper::ARM,false);return true;
    case ARM_TO_BACK:gripper::preset(gripper::ARM,true);return true;
    case DOOR_OPEN:case DOOR_CLOSE:
      gripper::move(gripper::DOOR,action==DOOR_OPEN?gripper::DOOR_OPEN_US:gripper::DOOR_CLOSED_US);
      return true;
    case DRIVE:case VELOCITY:case CAM_UP:case CAM_DOWN:return false;
  }
  return false;
}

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
  encoder::begin();
  bootId=esp_random();
  WiFi.mode(WIFI_STA);WiFi.setSleep(false);
  if(esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE)!=ESP_OK || esp_now_init()!=ESP_OK) {
    Serial.println("ERR ESP-NOW");return;
  }
  if(esp_now_register_recv_cb(onReceive)!=ESP_OK) {Serial.println("ERR CALLBACK");return;}
  Serial.print("Robot MAC: ");Serial.println(WiFi.macAddress());
  Serial.println("FOLLOW_V7 siap. Pastikan posisi ambil, lalu tekan B di Python.");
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

  // STOP, kehilangan radio, dan pergantian sesi menghentikan aksi gripper.
  bool interrupted=result==RUNNING &&
    (!fresh || p.session!=activeSession || p.action!=activeAction || p.request!=lastRequest);
  if(interrupted){
    if(activeAction==LIFT_UP || activeAction==LIFT_DOWN)gripper::stopLift();
    else if(activeAction==CAM_UP || activeAction==CAM_DOWN){}  // kamera: biarkan selesai
    else gripper::abortPickup();
    result=ABORTED;
  }
  if(valid && activeSession!=p.session){
    activeSession=p.session;lastRequest=0;result=NO_RESULT;
  }

  bool canDrive=fresh && !interrupted && !gripper::active() && !gripper::moving();
  bool velocity=canDrive && p.action==VELOCITY;
  bool drive=canDrive && p.action==DRIVE;
  float dt=0;
  bool sampled=wheelSpeed::sample(now,encoder::left(),encoder::right(),encoder::epoch,dt);
  if(!velocity || !velocityWasActive){
    wheelSpeed::left.integral=wheelSpeed::right.integral=0;
    regulatedLeft=regulatedRight=0;
  }
  if(velocity && (sampled || !velocityWasActive)){
    regulatedLeft=wheelSpeed::left.update(p.left,p.ffLeft,dt);
    regulatedRight=wheelSpeed::right.update(p.right,p.ffRight,dt);
  }
  if(velocity){
    if(!p.left || (regulatedLeft>0)!=(p.left>0))regulatedLeft=0;
    if(!p.right || (regulatedRight>0)!=(p.right>0))regulatedRight=0;
  }
  velocityWasActive=velocity;
  wheel(ENB,IN3,IN4,velocity?regulatedLeft:(drive?p.left:0),LEFT_POLARITY,previousLeft);
  wheel(ENA,IN1,IN2,velocity?regulatedRight:(drive?p.right:0),RIGHT_POLARITY,previousRight);
  if(previousLeft || previousRight)lastWheelMotion=now;

  bool localStop=gripper::pollSerial(!previousLeft && !previousRight &&
    result!=RUNNING && (!fresh || p.action==DRIVE));
  if(localStop && fresh && p.action!=DRIVE){
    lastRequest=p.request;
    result=ABORTED;
  }
  gripper::update();
  if(result==RUNNING && !gripper::active() && !gripper::moving()){
    result=(activeAction==PICKUP || activeAction==PREPARE) &&
      !gripper::readyForPickup()?ABORTED:DONE;
  }
  if(fresh && !interrupted && !localStop && p.action!=DRIVE && p.action!=VELOCITY && p.request!=lastRequest && result!=RUNNING &&
     now-lastWheelMotion>=WHEEL_SETTLE_MS){
    lastRequest=p.request;
    activeAction=static_cast<Action>(p.action);
    result=startAction(activeAction)?RUNNING:REJECTED;
  }
  if(valid && now-lastStatusAt>=STATUS_INTERVAL_MS){
    lastStatusAt=now;
    sendStatus(mac);
  }
  delay(5);
}
