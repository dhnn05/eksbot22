// ESP32 USB transmitter, Arduino-ESP32 3.x.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
#include "protocol.h"

const uint8_t CHANNEL=1;
uint8_t robotMac[]={0xE0,0x8C,0xFE,0x59,0x78,0x94};
uint32_t sessionId, sequenceId=0, lastInput=0, lastStop=0;
bool ready=false;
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
  if(status.magic!=MAGIC || status.session!=sessionId || status.result>ABORTED || status.ready>1)return;
  portENTER_CRITICAL(&statusGuard);
  latestStatus=status;haveStatus=true;
  portEXIT_CRITICAL(&statusGuard);
}

void handleLine() {
  if(!strcmp(line,"HELLO")){
    transmit(DRIVE,0,0,0);
    Serial.println("READY FOLLOW_V4");
    return;
  }
  int left=0,right=0; char extra;
  if(sscanf(line,"M %d %d %c",&left,&right,&extra)==2 &&
     left>=-255 && left<=255 && right>=-255 && right<=255){
    lastInput=millis();transmit(DRIVE,left,right,0);return;
  }
  const char keys[]="BPIKJLUOTF";
  const Action actions[]={PREPARE,PICKUP,LIFT_UP,LIFT_DOWN,GRIP_CLOSE,GRIP_OPEN,ARM_TO_FRONT,ARM_TO_BACK,CAM_UP,CAM_DOWN};
  const char *key=strchr(keys,line[0]);
  unsigned long request=0;
  if(key && *key && line[1]==' ' && line[2]>='0' && line[2]<='9' &&
     sscanf(line+2,"%lu %c",&request,&extra)==1 && request>0 && request<=UINT32_MAX){
    lastInput=millis();transmit(actions[key-keys],0,0,(uint32_t)request);return;
  }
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
  Serial.println("READY FOLLOW_V4");
}

void loop() {
  if(!ready){delay(10);return;}
  for(int n=0;n<128 && Serial.available();++n){
    char c=Serial.read();
    if(c=='\r')continue;
    if(c=='\n'){
      line[used]=0;
      if(overflow){transmit(DRIVE,0,0,0);Serial.println("ERR LINE");}
      else handleLine();
      used=0;overflow=false;
    }else if(used<sizeof(line)-1 && !overflow)line[used++]=c;
    else overflow=true;
  }
  if(millis()-lastInput>200 && millis()-lastStop>=50){
    transmit(DRIVE,0,0,0);lastStop=millis();
    used=0;overflow=false;
  }
  StatusPacket status;
  portENTER_CRITICAL(&statusGuard);
  bool available=haveStatus;
  if(available){status=latestStatus;haveStatus=false;}
  portEXIT_CRITICAL(&statusGuard);
  if(available){
    Serial.printf("ROBOT %lu %u %u\n",(unsigned long)status.request,
      (unsigned)status.result,(unsigned)status.ready);
    Serial.printf("ENC %ld %ld %u\n",(long)status.leftTicks,(long)status.rightTicks,(unsigned)status.camUs);
  }
  delay(1);
}
