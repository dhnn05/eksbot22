/* ESP32 klasik, Arduino-ESP32 3.x. Tidak memerlukan ESP32Servo.
   Satu modul gripper: penjepit GPIO16, rotasi base GPIO17.
   Serial 115200, Newline. Motor roda/lift/N20 dimatikan pada boot.
   Ini firmware uji USB mandiri; menggantikan receiver ESP-NOW sementara.
   AMBIL / startPickup(): jalankan satu siklus ambil dan simpan otomatis.
   Posisi awal dan akhir siklus: lift di bawah, lengan di depan, penjepit terbuka.
   Lepas balok di storage saat lift masih di atas.
   BAWAH_OK mengonfirmasi lift di posisi ambil dan lengan menghadap depan.
   Posisikan balok di antara rahang sebelum menjalankan siklus.
   Setelah STOP, posisi awal wajib diperiksa ulang.
   Motor N20 dan servo pintu/kamera tidak dioperasikan dalam tes ini.
   Sudut adalah pemetaan pulsa, bukan sudut fisik terukur.
   Penjepit: G 90 untuk membuka (1300 us), G 180 untuk mencengkeram (2600 us).
   G 0 mematikan sinyal penjepit.
   Base memakai posisi tetap 500us (depan) dan 2475us (belakang).
   Batas 4000us dipertahankan untuk base atas permintaan pengguna;
   bukan jaminan aman bagi servo. Kalibrasi tanpa beban, hentikan jika mentok.
*/
#include <Arduino.h>
#include <ctype.h>
#include <string.h>
#include <stdlib.h>

enum ServoId { GRIP, ARM, COUNT };
struct Axis {
  int pin, lowUs, highUs, zeroUs, endUs, pulse, target;
  bool enabled;
};
// Nilai tetap; tidak perlu mencatat endpoint atau W.
const int GRIP_MIN_US=0, GRIP_MAX_US=2600;
const int GRIP_OPEN_US=(GRIP_MIN_US+GRIP_MAX_US)/2; // G 90.
const int GRIP_CLOSE_US=GRIP_MAX_US;                // G 180.
const int ARM_FRONT_US=500, ARM_BACK_US=2475;
Axis axes[COUNT] = {
  {16, GRIP_MIN_US, GRIP_MAX_US, GRIP_MIN_US, GRIP_MAX_US, 1500, 1500, false},
  {17, 500, 4000, ARM_FRONT_US, ARM_BACK_US, 1500, 1500, false}
};
bool settleRequested[COUNT]={false,false};
bool ready=false;
uint32_t lastStep=0, lastMotion[COUNT]={0,0};
const uint32_t SETTLE_MS=1000;
char input[64]; size_t used=0; bool overflow=false;

// ===== LIFT =====
const int LIFT_ENA=15, LIFT_IN1=2, LIFT_IN2=5;
const int LIFT_POLARITY=-1; // Dibalik dari versi sebelumnya (+1).
const int LIFT_PWM=178;
const uint32_t MANUAL_LIFT_MS=100;
const uint32_t PICK_DOWN_MS=3750; // Dari posisi atas ke posisi ambil.
const uint32_t PICK_UP_MS=3750;   // Dari posisi ambil ke posisi bebas putaran.
bool lifting=false, bottomConfirmed=false;
uint32_t liftStarted=0,liftDuration=0;
enum PickupState { IDLE, CLOSE_GRIP, RAISE_PICK, ROTATE_BACK,
  OPEN_GRIP, ROTATE_FRONT, OPEN_FRONT, LOWER_HOME };
PickupState pickupState=IDLE;

void stopLift() {
  ledcWrite(LIFT_ENA,0);digitalWrite(LIFT_IN1,LOW);digitalWrite(LIFT_IN2,LOW);
  lifting=false;
}
void liftTimed(int dir,uint32_t duration) {
  stopLift();bottomConfirmed=false;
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
// Prototipe eksplisit agar fungsi urutan mudah dipakai dari handler ESP-NOW nanti.
bool busy(int id);
void move(int id,int us);
void preset(int id,bool end);
void startPickup();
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
  for(int i=0;i<COUNT;++i) Serial.printf(
    "%c pin=%d pulse=%d target=%d zero=%d end=%d ON=%d busy=%d\n",
    i==GRIP?'G':'A',axes[i].pin,axes[i].pulse,axes[i].target,
    axes[i].zeroUs,axes[i].endUs,axes[i].enabled,busy(i));
}
void help() {
  Serial.println("Perintah servo: G <0..180> | A <0..180> | HELP atau ?");
  Serial.println("G = penjepit (GPIO16), A = rotasi arm (GPIO17). Contoh: G 90, A 90.");
  Serial.println("AMBIL : jepit, lepas balok di storage dari atas, lalu kembali ke posisi ambil.");
  Serial.println("NAIK 1 / NAIK 2 / TURUN 1 / TURUN 2 : lift manual 1 atau 2 detik");
  Serial.println("NAIK / TURUN : 3750 ms | NAIK 300 / TURUN 300 : durasi dalam ms");
  Serial.println("LUP 100 / LDOWN 100 juga bisa digunakan. Rentang durasi 10..5000 ms.");
  Serial.println("BAWAH_OK : konfirmasi lift di posisi ambil dan lengan sudah di depan; buka penjepit.");
  Serial.println("GUS 1500 / AUS 1500 : pulsa langsung (us), gerak bertahap");
  Serial.println("G+ / G- / A+ / A- : ubah pulsa 25us");
  Serial.println("G0 / G180 : sama dengan G 0 / G 180 | A0 / A180 : depan/belakang");
  Serial.println("BUKA = G 90 (1300 us) | JEPIT = G 180 (2600 us) | DEPAN / BELAKANG");
  Serial.println("STATUS | STOP : hentikan motor/target servo | OFF : lepas torsi");
  Serial.println("Posisi tetap: A 0 = 500 us, A 180 = 2475 us.");
}
void move(int id,int us) {
  Axis &a=axes[id];
  if(busy(id)){Serial.println("Tunggu gerakan dan jeda selesai.");return;}
  if(us<a.lowUs || us>a.highUs){Serial.println("ERR pulsa di luar batas.");return;}
  settleRequested[id]=true;lastMotion[id]=millis();
  if(us==0) {
    a.pulse=0;a.target=0;a.enabled=false;ledcWrite(a.pin,0);
    Serial.println("GRIP 0 us: sinyal OFF. Gunakan BUKA untuk membuka rahang.");return;
  }
  if(!a.enabled){a.pulse=1500;output(id);a.enabled=true;}
  a.target=us;
  Serial.printf("%c target=%d us\n",id==GRIP?'G':'A',us);
}
void preset(int id,bool end) {
  if(id==GRIP){
    move(GRIP,end?GRIP_CLOSE_US:GRIP_OPEN_US);
    return;
  }
  move(ARM,end?ARM_BACK_US:ARM_FRONT_US);
}
void confirmPickupPosition() {
  if(lifting || busy(GRIP) || busy(ARM)){
    Serial.println("Tunggu semua gerakan selesai.");return;
  }
  if(axes[ARM].enabled && axes[ARM].pulse!=ARM_FRONT_US){
    Serial.println("Arahkan lengan ke depan saat lift bebas berputar, lalu kembali ke posisi ambil.");return;
  }
  // Operator sudah memastikan lengan menghadap depan.
  // Saat servo masih OFF, aktifkan langsung di posisi awal tanpa lewat posisi tengah.
  const int startPulse[COUNT]={GRIP_OPEN_US,ARM_FRONT_US};
  for(int i=0;i<COUNT;++i){
    if(!axes[i].enabled){
      axes[i].pulse=axes[i].target=startPulse[i];
      axes[i].enabled=true;
      output(i);
    }
  }
  preset(GRIP,false);
  bottomConfirmed=true;
  Serial.println("Posisi ambil dikonfirmasi. Tunggu rahang terbuka sebelum kirim AMBIL.");
}
// Panggil sekali untuk memulai siklus. loop() melanjutkan setiap tahap.
void startPickup() {
  if(pickupState!=IDLE || lifting || busy(GRIP) || busy(ARM)){
    Serial.println("BUSY: tunggu atau STOP.");return;
  }
  if(!bottomConfirmed || !axes[ARM].enabled || axes[ARM].pulse!=ARM_FRONT_US ||
     !axes[GRIP].enabled || axes[GRIP].pulse!=GRIP_OPEN_US){
    Serial.println("Siapkan posisi ambil: lift di bawah, lengan di depan, lalu kirim BAWAH_OK.");return;
  }
  preset(GRIP,true);
  pickupState=CLOSE_GRIP;
  Serial.println("STEP: jepit balok (G 180).");
}
// Panggil terus dalam loop(); tidak memakai delay panjang.
void updatePickup() {
  switch(pickupState) {
    case IDLE:break;
    case CLOSE_GRIP:
      if(!busy(GRIP)){liftTimed(1,PICK_UP_MS);pickupState=RAISE_PICK;Serial.println("STEP: naik membawa balok.");}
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
      if(!busy(ARM)){preset(GRIP,false);pickupState=OPEN_FRONT;Serial.println("STEP: pastikan penjepit terbuka (G 90).");}
      break;
    case OPEN_FRONT:
      if(!busy(GRIP)){liftTimed(-1,PICK_DOWN_MS);pickupState=LOWER_HOME;Serial.println("STEP: turun kembali ke posisi ambil.");}
      break;
    case LOWER_HOME:
      if(!lifting){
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
  if(!strcmp(s,"STOP") || !strcmp(s,"OFF")) {
    abortPickup();
    bool off=!strcmp(s,"OFF");
    for(int i=0;i<COUNT;++i){axes[i].target=axes[i].pulse;lastMotion[i]=millis();settleRequested[i]=true;
      if(off){ledcWrite(axes[i].pin,0);axes[i].enabled=false;settleRequested[i]=false;}}
    Serial.println(off?"Servo OFF: beban tidak ditahan.":"Tahan pulsa terakhir; posisi aktual tidak diukur.");return;
  }
  if(!strcmp(s,"AMBIL")){startPickup();return;}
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
    if(naik)ms=PICK_UP_MS;
    if(turun)ms=PICK_DOWN_MS;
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
  int id=s[0]=='G'?GRIP:s[0]=='A'?ARM:-1;
  if((s[0]=='C' || s[0]=='D') &&
     (isspace((unsigned char)s[1]) || isdigit((unsigned char)s[1]))) {
    Serial.println("C (kamera) dan D (pintu) tersedia pada sketch uji empat servo.");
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
  if(value<(direct?axes[id].lowUs:0) || value>(direct?axes[id].highUs:180)) {
    Serial.println(direct?"ERR pulsa di luar batas.":"ERR sudut harus 0..180 derajat.");
    return;
  }
  move(id,direct?(int)value:axes[id].zeroUs+(long)(axes[id].endUs-axes[id].zeroUs)*value/180);
}
void setup() {
  Serial.begin(115200);
  const int motorPins[]={33,25,26,27,14,12,15,2,5,18,19};
  for(int p:motorPins){pinMode(p,OUTPUT);digitalWrite(p,LOW);}
  for(int i=0;i<COUNT;++i) {
    pinMode(axes[i].pin,OUTPUT);digitalWrite(axes[i].pin,LOW);
    if(!ledcAttachChannel(axes[i].pin,50,14,i)){Serial.println("ERR PWM");return;}
    ledcWrite(axes[i].pin,0);
  }
  if(!ledcAttachChannel(LIFT_ENA,1000,8,2)){Serial.println("ERR PWM LIFT");return;}
  stopLift();
  ready=true;help();report();
}
void loop() {
  if(!ready){delay(10);return;}
  updateLift();
  uint32_t now=millis();
  if(now-lastStep>=20){lastStep=now;
    for(int i=0;i<COUNT;++i)if(axes[i].enabled && axes[i].pulse!=axes[i].target){
      int delta=axes[i].target-axes[i].pulse;
      axes[i].pulse+=constrain(delta,-10,10);output(i);lastMotion[i]=now;
    }
  }
  for(int budget=0;budget<32 && Serial.available();++budget){
    char c=Serial.read();
    if(c=='\r' || c=='\n'){
      if(overflow)Serial.println("ERR baris panjang.");
      else{input[used]=0;command(input);}
      used=0;overflow=false;
    } else if(!overflow){if(used<sizeof(input)-1)input[used++]=c;else overflow=true;}
  }
  updatePickup();
  delay(1);
}
