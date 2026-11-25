  // ESP32 USB transmitter, Arduino-ESP32 3.x.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include "protocol.h"

const uint8_t CHANNEL=1;
uint8_t robotMac[]={0xE0,0x8C,0xFE,0x59,0x78,0x94};
uint32_t sessionId, sequenceId=0, lastInput=0, lastStop=0;
uint32_t commandId=0;
bool ready=false;
Action heldAction=DRIVE;
uint32_t heldRequest=0;
bool holdAction=false;
char line[64]; size_t used=0; bool overflow=false;
portMUX_TYPE statusGuard=portMUX_INITIALIZER_UNLOCKED;
StatusPacket latestStatus={}; bool haveStatus=false;

void transmit(Action action,int left,int right,uint32_t request) {
  Packet p={MAGIC,sessionId,++sequenceId,request,(int16_t)left,(int16_t)right,(uint8_t)action};
  if(esp_now_send(robotMac,reinterpret_cast<const uint8_t*>(&p),sizeof(p))!=ESP_OK)
    Serial.println("ERR SEND");
}

void receiveStatus(const esp_now_recv_info_t* info,const uint8_t* data,int len) {
  if(!info || len!=sizeof(StatusPacket) || memcmp(info->src_addr,robotMac,6)!=0)return;
  StatusPacket status;memcpy(&status,data,sizeof(status));
  // result carries the receiver's pickup state IDLE..LOWER_HOME (0..7).
  if(status.magic!=MAGIC || status.session!=sessionId || status.result>7 || status.ready>1)return;
  portENTER_CRITICAL(&statusGuard);
  latestStatus=status;haveStatus=true;
  portEXIT_CRITICAL(&statusGuard);
}

void handleLine() {
  if(!strcmp(line,"HELLO")){
    holdAction=false;heldAction=DRIVE;heldRequest=0;
    transmit(DRIVE,0,0,0);
    Serial.println("READY FOLLOW_V2");
    return;
  }
  int left=0,right=0; char extra;
  if(sscanf(line,"M %d %d %c",&left,&right,&extra)==2 &&
     left>=-255 && left<=255 && right>=-255 && right<=255){
    lastInput=millis();
    if(holdAction)transmit(heldAction,0,0,heldRequest);
    else transmit(DRIVE,left,right,0);
    return;
  }
  char name[24]={}; int parameter=0; char trailing=0;
  int fields=sscanf(line,"C %23s %d %c",name,&parameter,&trailing);
  if(fields>=1){
    const uint32_t request=++commandId;
    if(!strcmp(name,"STOP")){
      holdAction=false;heldAction=DRIVE;heldRequest=0;
      lastInput=millis();transmit(DRIVE,0,0,0);return;
    }
    if(!strcmp(name,"BAWAH_OK")){
      heldAction=PREPARE;heldRequest=request;holdAction=true;
      lastInput=millis();transmit(PREPARE,0,0,request);return;
    }
    if(!strcmp(name,"AMBIL")){
      heldAction=PICKUP;heldRequest=request;holdAction=true;
      lastInput=millis();transmit(PICKUP,0,0,request);return;
    }
    ManualCommand cmd;
    bool hasParameter=false;
    if(!strcmp(name,"JEPIT"))cmd=CMD_GRIP;
    else if(!strcmp(name,"BUKA"))cmd=CMD_OPEN;
    else if(!strcmp(name,"DEPAN"))cmd=CMD_ARM_FRONT;
    else if(!strcmp(name,"BELAKANG"))cmd=CMD_ARM_BACK;
    else if(!strcmp(name,"NAIK")){cmd=CMD_LIFT_UP;hasParameter=true;}
    else if(!strcmp(name,"TURUN")){cmd=CMD_LIFT_DOWN;hasParameter=true;}
    else {holdAction=false;heldAction=DRIVE;heldRequest=0;transmit(DRIVE,0,0,0);Serial.println("ERR COMMAND");return;}
    if((hasParameter && (fields!=2 || parameter<10 || parameter>5000)) ||
       (!hasParameter && fields!=1)){
      holdAction=false;heldAction=DRIVE;heldRequest=0;
      transmit(DRIVE,0,0,0);Serial.println("ERR PARAM");return;
    }
    lastInput=millis();
    holdAction=false;heldAction=DRIVE;heldRequest=0;
    transmit(MANUAL,(int)cmd,hasParameter?parameter:0,request);return;
  }
  holdAction=false;heldAction=DRIVE;heldRequest=0;
  transmit(DRIVE,0,0,0);
  Serial.println("ERR COMMAND");
}

void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  if(esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE)!=ESP_OK || esp_now_init()!=ESP_OK){
    Serial.println("ERR INIT");return;
  }
  esp_now_peer_info_t peer={};memcpy(peer.peer_addr,robotMac,6);
  peer.channel=CHANNEL;peer.encrypt=false;peer.ifidx=WIFI_IF_STA;
  if(esp_now_add_peer(&peer)!=ESP_OK){Serial.println("ERR PEER");return;}
  sessionId=esp_random();
  if(esp_now_register_recv_cb(receiveStatus)!=ESP_OK){Serial.println("ERR CALLBACK");return;}
  ready=true;transmit(DRIVE,0,0,0);
  Serial.println("READY FOLLOW_V2");
}

void loop() {
  if(!ready){delay(10);return;}
  for(int n=0;n<128 && Serial.available();++n){
    char c=Serial.read();
    if(c=='\r')continue;
    if(c=='\n'){
      line[used]=0;
      if(overflow){holdAction=false;heldAction=DRIVE;heldRequest=0;transmit(DRIVE,0,0,0);Serial.println("ERR LINE");}
      else handleLine();
      used=0;overflow=false;
    }else if(used<sizeof(line)-1 && !overflow)line[used++]=c;
    else overflow=true;
  }
  if(millis()-lastInput>200 && millis()-lastStop>=50){
    holdAction=false;heldAction=DRIVE;heldRequest=0;
    transmit(DRIVE,0,0,0);lastStop=millis();
    used=0;overflow=false;
  }
  StatusPacket status;
  portENTER_CRITICAL(&statusGuard);
  bool available=haveStatus;
  if(available){status=latestStatus;haveStatus=false;}
  portEXIT_CRITICAL(&statusGuard);
  if(available){
    const unsigned flags=status.ready?FLAG_PICKUP_READY:0;
    Serial.printf("S %u %u\n",(unsigned)status.result,flags);
    if(holdAction && status.request==heldRequest && status.result==0){
      // PREPARE is complete when its response arrives. PICKUP remains held
      // while the receiver reports a non-idle pickup state.
      holdAction=false;heldAction=DRIVE;heldRequest=0;
    }
  }
  delay(1);
}