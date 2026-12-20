#pragma once

#include <Arduino.h>
#include <ctype.h>
#include <string.h>
#include <stdlib.h>
#include "encoder.h"

namespace gripper {

enum ServoId { GRIP, ARM, CAM, DOOR, COUNT };
struct Axis {
  int pin, lowUs, highUs, zeroUs, endUs, pulse, target;
  bool enabled;
};
// Nilai tetap; tidak perlu mencatat endpoint atau W.
const int GRIP_MIN_US=0, GRIP_MAX_US=2600;
const int GRIP_OPEN_US=(GRIP_MIN_US+GRIP_MAX_US)/2; // G 90.
const int GRIP_CLOSE_US=GRIP_MAX_US;                // G 180.
const int ARM_FRONT_US=500, ARM_BACK_US=2475;
// Kalibrasi nominal servo 3 dan 4: 0..180 derajat = 500..2500 us.
const int CAM_PIN=4, DOOR_PIN=0;
const int CAM_MIN_US=1500, CAM_MAX_US=2000, CAM_HOME_US=1500;
const int DOOR_OPEN_US=500, DOOR_CLOSED_US=500+(2000*165+90)/180; // 165 deg, 2333 us
const int CAM_STEP_US=50;   // satu langkah tombol T/F
const int CAM_UP_SIGN=+1;   // ganti -1 bila "naik" justru menunduk
Axis axes[COUNT] = {
  {16, GRIP_MIN_US, GRIP_MAX_US, GRIP_MIN_US, GRIP_MAX_US, 1500, 1500, false},
  {17, 500, 4000, ARM_FRONT_US, ARM_BACK_US, 1500, 1500, false},
  {CAM_PIN, CAM_MIN_US, CAM_MAX_US, 500, 2500, CAM_HOME_US, CAM_HOME_US, false},
  {DOOR_PIN, DOOR_OPEN_US, DOOR_CLOSED_US, 500, 2500, DOOR_CLOSED_US, DOOR_CLOSED_US, false}
};
bool settleRequested[COUNT]={};
uint32_t lastStep=0, lastMotion[COUNT]={};
const uint32_t SETTLE_MS=1000;
char input[64]; size_t used=0; bool overflow=false;

// ===== LIFT =====
const int LIFT_ENA=15, LIFT_IN1=2, LIFT_IN2=5;
const int LIFT_POLARITY=-1; // Dibalik dari versi sebelumnya (+1).
const int LIFT_PWM=178;
const uint32_t MANUAL_LIFT_MS=100;
const uint32_t PICK_DOWN_MS=5000; // Dari posisi atas ke posisi ambil.
const uint32_t PICK_UP_MS=5000;   // Dari posisi ambil ke posisi bebas putaran.
uint8_t liftState=0;
bool lifting=false, bottomConfirmed=false;
uint32_t liftStarted=0,liftDuration=0;
enum PickupState { IDLE, CLOSE_GRIP, RAISE_PICK, ROTATE_BACK,
  OPEN_GRIP, ROTATE_FRONT, OPEN_FRONT, LOWER_HOME };
PickupState pickupState=IDLE;

void stopLift() {
  ledcWrite(LIFT_ENA,0);digitalWrite(LIFT_IN1,LOW);digitalWrite(LIFT_IN2,LOW);
  lifting=false;liftState=0;
}
void liftTimed(int dir,uint32_t duration) {
  stopLift();bottomConfirmed=false;
  liftState=dir>0?1:2;
  dir*=LIFT_POLARITY;
  digitalWrite(LIFT_IN1,dir>0?HIGH:LOW);digitalWrite(LIFT_IN2,dir<0?HIGH:LOW);
  liftStarted=millis();liftDuration=duration;lifting=true;
  ledcWrite(LIFT_ENA,LIFT_PWM);
}
void updateLift() {if(lifting && millis()-liftStarted>=liftDuration)stopLift();}
void abortPickup() {
  stopLift();pickupState=IDLE;bottomConfirmed=false;
  for(int i=0;i<COUNT;++i){axes[i].target=axes[i].pulse;lastMotion[i]=millis();settleRequested[i]=true;}
  Serial.println("ABORT: kembalikan lift ke posisi ambil dan lengan ke depan, lalu kirim BAWAH_OK.");
}
// Prototipe untuk fungsi yang dipakai oleh kontrol pickup.
bool busy(int id);
void move(int id,int us);
void preset(int id,bool end);
bool startPickup();
void updatePickup();

bool busy(int id) {
  return (axes[id].enabled && axes[id].pulse!=axes[id].target) ||
    (settleRequested[id] && millis()-lastMotion[id]<SETTLE_MS);
}
void output(int id) {
  ledcWrite(axes[id].pin, ((uint32_t)axes[id].pulse*16384UL+10000UL)/20000UL);
}
void report() {
  Serial.printf("PickupState=%d lift=%d bottomConfirmed=%d\n",(int)pickupState,lifting,bottomConfirmed);
  Serial.printf("ENC left=%ld right=%ld\n",(long)encoder::left(),(long)encoder::right());
  for(int i=0;i<COUNT;++i) Serial.printf(
    "%c pin=%d pulse=%d target=%d zero=%d end=%d ON=%d busy=%d\n",
    "GACD"[i],axes[i].pin,axes[i].pulse,axes[i].target,
    axes[i].zeroUs,axes[i].endUs,axes[i].enabled,busy(i));
}
void help() {
  Serial.println("Perintah servo: G <0..180> | A <0..180> | HELP atau ?");
  Serial.println("G = penjepit (GPIO16), A = rotasi arm (GPIO17). Contoh: G 90, A 90.");
  Serial.println("Siklus AMBIL dijalankan otomatis dari program kamera.");
  Serial.println("NAIK 1 / NAIK 2 / TURUN 1 / TURUN 2 : lift manual 1 atau 2 detik");
  Serial.println("NAIK / TURUN : 3750 ms | NAIK 300 / TURUN 300 : durasi dalam ms");
  Serial.println("LUP 100 / LDOWN 100 juga bisa digunakan. Rentang durasi 10..5000 ms.");
  Serial.println("BAWAH_OK : konfirmasi lift di posisi ambil dan lengan sudah di depan; buka penjepit.");
  Serial.println("GUS 1500 / AUS 1500 : pulsa langsung (us), gerak bertahap");
  Serial.println("G+ / G- / A+ / A- : ubah pulsa 25us");
  Serial.println("G0 / G180 : sama dengan G 0 / G 180 | A0 / A180 : depan/belakang");
  Serial.println("BUKA = G 90 (1300 us) | JEPIT = G 180 (2600 us) | DEPAN / BELAKANG");
  Serial.println("C <90..135> | C+ / C- | CUS 1500 : servo kamera (GPIO4), tetap ditahan saat OFF");
  Serial.println("D0 buka / D90 / D165 tutup trapdoor (GPIO0)");
  Serial.println("ENC0 : nol-kan encoder (STATUS menampilkan hitungan)");
  Serial.println("STATUS | STOP : hentikan motor/target servo | OFF : lepas torsi");
  Serial.println("Posisi tetap: A 0 = 500 us, A 180 = 2475 us.");
}
void move(int id,int us) {
  Axis &a=axes[id];
  if(id!=CAM && busy(id)){Serial.println("Tunggu gerakan dan jeda selesai.");return;}
  if(us<a.lowUs || us>a.highUs){Serial.println("ERR pulsa di luar batas.");return;}
  settleRequested[id]=(id!=CAM);lastMotion[id]=millis();
  if(us==0) {
    a.pulse=0;a.target=0;a.enabled=false;ledcWrite(a.pin,0);
    Serial.println("GRIP 0 us: sinyal OFF. Gunakan BUKA untuk membuka rahang.");return;
  }
  if(!a.enabled){a.pulse=id==DOOR?DOOR_CLOSED_US:1500;output(id);a.enabled=true;}
  a.target=us;
  Serial.printf("%c target=%d us\n","GACD"[id],us);
}
void preset(int id,bool end) {
  if(id==GRIP){
    move(GRIP,end?GRIP_CLOSE_US:GRIP_OPEN_US);
    return;
  }
  move(ARM,end?ARM_BACK_US:ARM_FRONT_US);
}
// Satu langkah kamera; tidak ikut menahan roda/gripper (tidak masuk moving()).
bool nudgeCamera(int dir) {
  Axis &a=axes[CAM];
  int us=constrain(a.target+dir*CAM_UP_SIGN*CAM_STEP_US,a.lowUs,a.highUs);
  if(us!=a.target)move(CAM,us);
  return true;
}
bool active() {return pickupState!=IDLE;}
bool moving() {return lifting || busy(GRIP) || busy(ARM) || busy(DOOR);}
bool readyForPickup() {
  return !active() && !moving() && bottomConfirmed &&
    axes[DOOR].enabled && axes[DOOR].pulse==DOOR_CLOSED_US &&
    axes[ARM].enabled && axes[ARM].pulse==ARM_FRONT_US &&
    axes[GRIP].enabled && axes[GRIP].pulse==GRIP_OPEN_US;
}
bool confirmPickupPosition() {
  if(busy(DOOR) || (axes[DOOR].enabled && axes[DOOR].pulse!=DOOR_CLOSED_US)){
    Serial.println("Tutup pintu dengan D165 sebelum BAWAH_OK.");return false;
  }
  if(lifting || busy(GRIP) || busy(ARM)){
    Serial.println("Tunggu semua gerakan selesai.");return false;
  }
  if(axes[ARM].enabled && axes[ARM].pulse!=ARM_FRONT_US){
    Serial.println("Arahkan lengan ke depan saat lift bebas berputar, lalu kembali ke posisi ambil.");return false;
  }
  // Operator sudah memastikan lengan menghadap depan.
  // Saat servo masih OFF, aktifkan langsung di posisi awal tanpa lewat posisi tengah.
  const int startPulse[COUNT]={GRIP_OPEN_US,ARM_FRONT_US,CAM_HOME_US,DOOR_CLOSED_US};
  for(int i=0;i<COUNT;++i){
    if(!axes[i].enabled){
      axes[i].pulse=axes[i].target=startPulse[i];
      axes[i].enabled=true;
      output(i);
    }
  }
  preset(GRIP,false);
  bottomConfirmed=true;
  Serial.println("Posisi ambil dikonfirmasi. Tunggu rahang terbuka.");
  return true;
}
// Panggil sekali untuk memulai siklus. loop() melanjutkan setiap tahap.
bool startPickup() {
  if(pickupState!=IDLE || lifting || busy(GRIP) || busy(ARM)){
    Serial.println("BUSY: tunggu atau STOP.");return false;
  }
  if(!readyForPickup()){
    Serial.println("Siapkan posisi ambil: lift di bawah, lengan di depan, lalu kirim BAWAH_OK.");return false;
  }
  preset(GRIP,true);
  pickupState=CLOSE_GRIP;
  Serial.println("STEP: jepit balok (G 180).");
  return true;
}
// Panggil terus dalam loop(); tidak memakai delay panjang.
void updatePickup() {
  switch(pickupState) {
    case IDLE:break;
    case CLOSE_GRIP:
      if(!busy(GRIP)){
        liftTimed(1,PICK_UP_MS);pickupState=RAISE_PICK;
        Serial.printf("STEP: naik membawa balok (%lu ms).\n",(unsigned long)PICK_UP_MS);
      }
      break;
    case RAISE_PICK:
      if(!lifting){preset(ARM,true);pickupState=ROTATE_BACK;Serial.println("STEP: putar ke storage; visi gerak harus dijeda.");}
      break;
    case ROTATE_BACK:
      if(!busy(ARM)){preset(GRIP,false);pickupState=OPEN_GRIP;Serial.println("STEP: buka penjepit (G 90) untuk melepas balok dari atas.");}
      break;
    case OPEN_GRIP:
      if(!busy(GRIP)){preset(ARM,false);pickupState=ROTATE_FRONT;Serial.println("STEP: putar kembali ke depan.");}
      break;
    case ROTATE_FRONT:
      if(!busy(ARM)){
        liftTimed(-1,PICK_DOWN_MS);pickupState=LOWER_HOME;
        Serial.println("STEP: turun ke posisi ambil.");
      }
      break;
    case LOWER_HOME:
      if(!lifting){
        preset(GRIP,false);pickupState=OPEN_FRONT;
        Serial.println("STEP: pastikan rahang terbuka di bawah.");
      }
      break;
    case OPEN_FRONT:
      if(!busy(GRIP)){
        pickupState=IDLE;bottomConfirmed=true;
        Serial.println("PICKUP_DONE: kembali ke posisi ambil berdasarkan timer. Siap untuk balok berikutnya.");
      }
      break;
  }
}

void command(char *s) {
  while(*s && isspace((unsigned char)*s))++s;
  size_t n=strlen(s);
  while(n && isspace((unsigned char)s[n-1]))s[--n]=0;
  for(size_t i=0;i<n;++i)s[i]=toupper((unsigned char)s[i]);
  if(!n)return;
  if(!strcmp(s,"HELP") || !strcmp(s,"?")){help();return;}
  if(!strcmp(s,"STATUS")){report();return;}
  if(!strcmp(s,"ENC0")){encoder::reset();Serial.println("Encoder dinolkan.");return;}
  if(!strcmp(s,"STOP") || !strcmp(s,"OFF")) {
    abortPickup();
    bool off=!strcmp(s,"OFF");
    for(int i=0;i<COUNT;++i){axes[i].target=axes[i].pulse;lastMotion[i]=millis();settleRequested[i]=true;
      if(off && i!=CAM){ledcWrite(axes[i].pin,0);axes[i].enabled=false;settleRequested[i]=false;}}
    Serial.println(off?"Servo OFF (kamera tetap ditahan): beban tidak ditahan.":"Tahan pulsa terakhir; posisi aktual tidak diukur.");return;
  }
  if(pickupState!=IDLE){Serial.println("Siklus aktif; perintah tersedia: STATUS, STOP, OFF.");return;}
  if(!strcmp(s,"BAWAH_OK")){confirmPickupPosition();return;}
  const size_t wordLength=strcspn(s," \t");
  const bool naik=(wordLength==4 && !strncmp(s,"NAIK",4));
  const bool turun=(wordLength==5 && !strncmp(s,"TURUN",5));
  const bool up=naik ||
                (wordLength==3 && !strncmp(s,"LUP",3));
  const bool down=turun ||
                  (wordLength==5 && !strncmp(s,"LDOWN",5));
  if(up || down) {
    if(lifting || busy(GRIP) || busy(ARM)) {
      Serial.println("Tunggu semua gerakan selesai atau kirim STOP.");
      return;
    }
    const char *duration=s+wordLength;
    while(isspace((unsigned char)*duration))++duration;
    long ms=MANUAL_LIFT_MS;
    if(naik || turun)ms=3750;  // Durasi manual via serial tetap.
    if(*duration) {
      char *end;
      ms=strtol(duration,&end,10);
      if((naik || turun) && (ms==1 || ms==2))ms*=1000;
      if(end==duration || *end || ms<10 || ms>5000) {
        Serial.println("ERR durasi lift. Contoh: NAIK 1, TURUN 2, atau LUP 300 (ms).");
        return;
      }
    }
    liftTimed(up?1:-1,(uint32_t)ms);
    Serial.printf("Lift %s %ld ms\n",up?"naik":"turun",ms);
    return;
  }
  if(lifting){Serial.println("Lift aktif; STOP untuk menghentikan.");return;}
  if(!strcmp(s,"BUKA")){preset(GRIP,false);return;}
  if(!strcmp(s,"JEPIT")){preset(GRIP,true);return;}
  if(!strcmp(s,"DEPAN")){preset(ARM,false);return;}
  if(!strcmp(s,"BELAKANG")){preset(ARM,true);return;}
  int id=s[0]=='G'?GRIP:s[0]=='A'?ARM:s[0]=='C'?CAM:-1;
  if(s[0]=='D'){
    if(!strcmp(s,"D0") || !strcmp(s,"D 0"))move(DOOR,DOOR_OPEN_US);
    else if(!strcmp(s,"D90") || !strcmp(s,"D 90"))move(DOOR,1500);
    else if(!strcmp(s,"D165") || !strcmp(s,"D 165"))move(DOOR,DOOR_CLOSED_US);
    else Serial.println("Gunakan D0, D90 atau D165.");
    return;
  }
  if(id<0){Serial.println("ERR perintah; HELP untuk bantuan.");return;}
  if(!strcmp(s+1,"+") || !strcmp(s+1,"-")) {
    move(id,(axes[id].enabled?axes[id].pulse:1500)+(s[1]=='+'?25:-25));return;
  }
  bool direct=!strncmp(s+1,"US ",3);
  // Format dari sketch uji servo menerima spasi, tab, atau angka langsung.
  char *p=s+(direct?4:1), *end;
  long value=strtol(p,&end,10);
  if(end==p || *end){Serial.println("ERR format. Contoh: G 90. Ketik HELP.");return;}
  if(id==CAM && !direct && (value<90 || value>135)){
    Serial.println("Kamera 90..135 derajat.");return;
  }
  if(value<(direct?axes[id].lowUs:0) || value>(direct?axes[id].highUs:180)) {
    Serial.println(direct?"ERR pulsa di luar batas.":"ERR sudut harus 0..180 derajat.");
    return;
  }
  move(id,direct?(int)value:axes[id].zeroUs+(long)(axes[id].endUs-axes[id].zeroUs)*value/180);
}
bool begin() {
  const int motorPins[]={LIFT_ENA,LIFT_IN1,LIFT_IN2,18,19};
  for(int pin:motorPins){pinMode(pin,OUTPUT);digitalWrite(pin,LOW);}
  for(int i=0;i<COUNT;++i) {
    pinMode(axes[i].pin,OUTPUT);digitalWrite(axes[i].pin,LOW);
    if(!ledcAttach(axes[i].pin,50,14))return false;
    ledcWrite(axes[i].pin,0);
  }
  if(!ledcAttach(LIFT_ENA,1000,8))return false;
  stopLift();
  // Kamera langsung ke sudut awal tetap, supaya zona jepit (G) selalu sama tiap boot.
  axes[CAM].pulse=axes[CAM].target=CAM_HOME_US;axes[CAM].enabled=true;output(CAM);
  axes[DOOR].pulse=axes[DOOR].target=DOOR_CLOSED_US;
  axes[DOOR].enabled=true;output(DOOR);
  return true;
}
void update() {
  updateLift();
  uint32_t now=millis();
  if(now-lastStep>=20){lastStep=now;
    for(int i=0;i<COUNT;++i)if(axes[i].enabled && axes[i].pulse!=axes[i].target){
      int delta=axes[i].target-axes[i].pulse;
      const int step=(i==GRIP && pickupState==CLOSE_GRIP && delta>0)?20:10;
      axes[i].pulse+=constrain(delta,-step,step);output(i);lastMotion[i]=now;
    }
  }
  updatePickup();
}
bool pollSerial(bool allowManual) {
  bool stopped=false;
  for(int budget=0;budget<32 && Serial.available();++budget){
    char c=Serial.read();
    if(c=='\r' || c=='\n'){
      if(overflow)Serial.println("ERR baris panjang.");
      else {
        input[used]=0;
        if(allowManual || !strcmp(input,"STOP") || !strcmp(input,"STATUS")){
          command(input);
          const char *word=input+strspn(input," \t");
          if(!strcmp(word,"STOP") || !strcmp(word,"OFF"))stopped=true;
        }
        else if(used)Serial.println("Gerakan remote aktif. Gunakan STOP sebelum pemulihan manual.");
      }
      used=0;overflow=false;
    } else if(!overflow){if(used<sizeof(input)-1)input[used++]=c;else overflow=true;}
  }
  return stopped;
}

} // namespace gripper
