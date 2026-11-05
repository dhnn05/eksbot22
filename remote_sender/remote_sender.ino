// ESP32 USB transmitter, Arduino-ESP32 3.x. Based on user's ESP-NOW sender.
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_system.h>
const uint8_t CHANNEL = 1; // Must match robot; camera is a separate board.
uint8_t robotMac[] = {0xE0,0x8C,0xFE,0x59,0x78,0x94};
struct __attribute__((packed)) Packet { uint32_t magic, session, sequence; int16_t left, right; };
static_assert(sizeof(Packet)==16,"Packet size");
const uint32_t MAGIC=0x52425431;
uint32_t sessionId, sequenceId=0, lastInput=0, lastStop=0;
bool ready=false;
char line[64]; size_t used=0; bool overflow=false;
void transmit(int left, int right) {
  Packet p={MAGIC,sessionId,++sequenceId,(int16_t)left,(int16_t)right};
  if(esp_now_send(robotMac,(uint8_t*)&p,sizeof(p))!=ESP_OK) Serial.println("ERR SEND");
}
void handleLine() {
  if(!strcmp(line,"HELLO")) { transmit(0,0); Serial.println("READY FOLLOW_V1"); return; }
  int left=0,right=0; char extra;
  if(sscanf(line,"M %d %d %c",&left,&right,&extra)==2 &&
     left>=-255 && left<=255 && right>=-255 && right<=255) {
    lastInput=millis(); transmit(left,right);
  } else { transmit(0,0); Serial.println("ERR COMMAND"); }
}
void setup() {
  Serial.begin(115200);
  WiFi.mode(WIFI_STA); WiFi.setSleep(false);
  if(esp_wifi_set_channel(CHANNEL,WIFI_SECOND_CHAN_NONE)!=ESP_OK || esp_now_init()!=ESP_OK) {
    Serial.println("ERR INIT"); return;
  }
  esp_now_peer_info_t peer={}; memcpy(peer.peer_addr,robotMac,6);
  peer.channel=CHANNEL; peer.encrypt=false; peer.ifidx=WIFI_IF_STA;
  if(esp_now_add_peer(&peer)!=ESP_OK) {Serial.println("ERR PEER");return;}
  sessionId=esp_random(); ready=true; transmit(0,0);
  Serial.println("READY FOLLOW_V1");
}
void loop() {
  if(!ready) {delay(10);return;}
  // Bounded serial work; timeout remains serviced even under noisy input.
  for(int n=0;n<128 && Serial.available();n++) {
    char c=Serial.read();
    if(c=='\r') continue;
    if(c=='\n') {
      line[used]=0;
      if(overflow) {transmit(0,0);Serial.println("ERR LINE");}
      else handleLine();
      used=0;overflow=false;
    } else if(used<sizeof(line)-1 && !overflow) line[used++]=c;
    else overflow=true;
  }
  if(millis()-lastInput>200 && millis()-lastStop>=50) {
    transmit(0,0);lastStop=millis();
    // Discard partial command after host has stopped communicating.
    used=0;overflow=false;
  }
  delay(1);
}
