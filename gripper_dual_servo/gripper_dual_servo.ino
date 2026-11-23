/* ESP32 klasik, Arduino-ESP32 3.x. Tidak memerlukan ESP32Servo.
   Satu modul gripper: penjepit GPIO17, rotasi base GPIO16.
   Serial 115200, Newline. Motor roda/lift/N20 dimatikan pada boot.
   Ini firmware uji USB mandiri; menggantikan receiver ESP-NOW sementara.
   startPickup()/updatePickup(): urutan ambil dan simpan SATU balok.
   Cek posisi balok menunggu ALIGN_OK dari laptop/operator; bukan deteksi onboard.
   TOP_OK mengonfirmasi posisi awal lift di atas dan bebas putaran.
   Setelah STOP/timeout posisi awal wajib diperiksa ulang.
   Motor N20 dan servo pintu/kamera tidak dioperasikan dalam tes ini.
   Sudut adalah pemetaan pulsa, bukan sudut fisik terukur.
   Batas 4000us dipertahankan untuk kalibrasi base atas permintaan pengguna;
   bukan jaminan aman bagi servo. Kalibrasi tanpa beban, hentikan jika mentok.
*/
#include <Arduino.h>
#include <Preferences.h>
#include <ctype.h>
#include <string.h>
#include <stdlib.h>

enum ServoId { GRIP, ARM, COUNT };
struct Axis {
  int pin, lowUs, highUs, zeroUs, endUs, pulse, target;
  bool enabled, calibrated;
};
Axis axes[COUNT] = {
  {17, 500, 2500, 1000, 2000, 1500, 1500, false, false},
  {16, 500, 4000, 1000, 2000, 1500, 1500, false, false}
};
Preferences prefs;
bool ready=false, storage=false;
uint32_t lastStep=0, lastMotion[COUNT]={0,0};
const uint32_t SETTLE_MS=1000;
char input[64]; size_t used=0; bool overflow=false;

// ===== KALIBRASI LIFT: contoh durasi, WAJIB disesuaikan mekanismemu =====
const int LIFT_ENA=15, LIFT_IN1=2, LIFT_IN2=5;
const int LIFT_POLARITY=1; // -1 jika LUP justru turun.
const int LIFT_PWM=178;
const uint32_t PICK_DOWN_MS=300; // Dari posisi atas ke posisi ambil.
const uint32_t PICK_UP_MS=300;   // Dari posisi ambil ke posisi bebas putaran.
const uint32_t PLACE_DOWN_MS=150; // Dari atas ke storage SATU balok.
const uint32_t PLACE_UP_MS=150;   // Kembali ke posisi bebas putaran.
const uint32_t ALIGN_SETTLE_MS=800, ALIGN_TIMEOUT_MS=15000;
bool lifting=false, topConfirmed=false;
uint32_t liftStarted=0,liftDuration=0,stateStarted=0;
enum PickupState { IDLE, PREPARE, LOWER_PICK, WAIT_ALIGN, CLOSE_GRIP,
  RAISE_PICK, ROTATE_BACK, LOWER_PLACE, OPEN_GRIP, RAISE_CLEAR, ROTATE_FRONT };
PickupState pickupState=IDLE;

void stopLift() {
  ledcWrite(LIFT_ENA,0);digitalWrite(LIFT_IN1,LOW);digitalWrite(LIFT_IN2,LOW);
  lifting=false;
}
void liftTimed(int dir,uint32_t duration) {
  stopLift();topConfirmed=false;
  dir*=LIFT_POLARITY;
  digitalWrite(LIFT_IN1,dir>0?HIGH:LOW);digitalWrite(LIFT_IN2,dir<0?HIGH:LOW);
  liftStarted=millis();liftDuration=duration;lifting=true;
  ledcWrite(LIFT_ENA,LIFT_PWM);
}
void updateLift() {if(lifting && millis()-liftStarted>=liftDuration)stopLift();}
void abortPickup() {
  stopLift();pickupState=IDLE;topConfirmed=false;
  for(int i=0;i<COUNT;++i){axes[i].target=axes[i].pulse;lastMotion[i]=millis();}
  Serial.println("ABORT: cek posisi lift, lalu TOP_OK di posisi atas. Servo menahan pulsa terakhir.");
}
// Prototipe eksplisit agar fungsi urutan mudah dipakai dari handler ESP-NOW nanti.
bool busy(int id);
void move(int id,int us);
void preset(int id,bool end);
void startPickup();
void updatePickup();

bool validEndpoints(int id, int a, int b) {
  return a>=axes[id].lowUs && a<=axes[id].highUs &&
    b>=axes[id].lowUs && b<=axes[id].highUs && abs(a-b)>=100;
}
bool busy(int id) {
  return axes[id].enabled && (axes[id].pulse!=axes[id].target ||
    millis()-lastMotion[id]<SETTLE_MS);
}
void output(int id) {
  ledcWrite(axes[id].pin, ((uint32_t)axes[id].pulse*16384UL+10000UL)/20000UL);
}
void report() {
  Serial.printf("PickupState=%d lift=%d topConfirmed=%d\n",(int)pickupState,lifting,topConfirmed);
  for(int i=0;i<COUNT;++i) Serial.printf(
    "%c pin=%d pulse=%d target=%d zero=%d end=%d ON=%d calibrated=%d busy=%d\n",
    i==GRIP?'G':'A',axes[i].pin,axes[i].pulse,axes[i].target,
    axes[i].zeroUs,axes[i].endUs,axes[i].enabled,axes[i].calibrated,busy(i));
}
void help() {
  Serial.println("AMBIL : startPickup | ALIGN_OK : posisi blok sesuai | ALIGN_FAIL : batal");
  Serial.println("LUP 100 / LDOWN 100 : lift manual, durasi ms 10..5000");
  Serial.println("TOP_OK : konfirmasi lift di atas & arm bebas berputar; baru AMBIL");
  Serial.println("G 90 / A 90 : sudut perintah 0..180");
  Serial.println("GUS 1500 / AUS 1500 : pulsa langsung (us), gerak bertahap");
  Serial.println("G+ / G- / A+ / A- : ubah pulsa 25us");
  Serial.println("G0 / G180 / A0 / A180 : catat pulsa sekarang sebagai endpoint");
  Serial.println("BUKA / JEPIT / DEPAN / BELAKANG : posisi hasil kalibrasi");
  Serial.println("W : simpan | STATUS | STOP : tahan pulsa terakhir | OFF : lepas torsi");
  Serial.println("Kalibrasi G0=buka, G180=jepit, A0=depan, A180=belakang.");
}
void move(int id,int us) {
  Axis &a=axes[id];
  if(busy(id)){Serial.println("Tunggu gerakan dan jeda selesai.");return;}
  if(us<a.lowUs || us>a.highUs){Serial.println("ERR pulsa di luar batas.");return;}
  if(!a.enabled){a.pulse=1500;output(id);a.enabled=true;}
  a.target=us;lastMotion[id]=millis();
  Serial.printf("%c target=%d us\n",id==GRIP?'G':'A',us);
}
void endpoint(int id,bool end) {
  Axis &a=axes[id];
  if(!a.enabled || busy(id)){Serial.println("Aktifkan servo dan tunggu diam.");return;}
  if(end)a.endUs=a.pulse;else a.zeroUs=a.pulse;
  // Kedua endpoint harus dicatat pada sesi kalibrasi, atau dimuat dari storage.
  static uint8_t recorded[COUNT]={0,0};
  recorded[id]|=end?2:1;
  a.calibrated=(recorded[id]==3 && validEndpoints(id,a.zeroUs,a.endUs));
  report();Serial.println("Endpoint di RAM. Catat kedua ujung, lalu W untuk simpan.");
}
void preset(int id,bool end) {
  if(!axes[id].calibrated){Serial.println("Kalibrasi kedua endpoint terlebih dahulu.");return;}
  move(id,end?axes[id].endUs:axes[id].zeroUs);
}
// Fungsi utama yang diminta: panggil sekali untuk memulai.
void startPickup() {
  if(pickupState!=IDLE || lifting || busy(GRIP) || busy(ARM)){
    Serial.println("BUSY: tunggu atau STOP.");return;
  }
  if(!axes[GRIP].calibrated || !axes[ARM].calibrated){
    Serial.println("Kalibrasi G0/G180 dan A0/A180 dahulu, lalu W.");return;
  }
  if(!topConfirmed){Serial.println("Tempatkan lift di atas, periksa clearance, kirim TOP_OK.");return;}
  // Posisi awal atas sudah dikonfirmasi operator; sekarang buka dan arahkan depan.
  preset(GRIP,false);preset(ARM,false);pickupState=PREPARE;
  Serial.println("STEP: persiapan gripper terbuka dan arm depan.");
}
// Panggil terus dalam loop(); tidak memakai delay panjang.
void updatePickup() {
  switch(pickupState) {
    case IDLE:break;
    case PREPARE:
      if(!busy(GRIP) && !busy(ARM)) {
        liftTimed(-1,PICK_DOWN_MS);pickupState=LOWER_PICK;
        Serial.println("STEP: turun ke posisi ambil.");
      }break;
    case LOWER_PICK:
      if(!lifting){pickupState=WAIT_ALIGN;stateStarted=millis();
        Serial.println("CHECK_BLOCK: periksa gambar terbaru setelah kamera stabil. Kirim ALIGN_OK atau ALIGN_FAIL.");}
      break;
    case WAIT_ALIGN:
      if(millis()-stateStarted>=ALIGN_TIMEOUT_MS){Serial.println("ALIGN_TIMEOUT");abortPickup();}
      break;
    case CLOSE_GRIP:
      if(!busy(GRIP)){liftTimed(1,PICK_UP_MS);pickupState=RAISE_PICK;Serial.println("STEP: naik membawa balok.");}
      break;
    case RAISE_PICK:
      if(!lifting){preset(ARM,true);pickupState=ROTATE_BACK;Serial.println("STEP: putar ke storage; visi gerak harus dijeda.");}
      break;
    case ROTATE_BACK:
      if(!busy(ARM)){liftTimed(-1,PLACE_DOWN_MS);pickupState=LOWER_PLACE;Serial.println("STEP: turun ke posisi penempatan.");}
      break;
    case LOWER_PLACE:
      if(!lifting){preset(GRIP,false);pickupState=OPEN_GRIP;Serial.println("STEP: buka penjepit untuk meletakkan balok.");}
      break;
    case OPEN_GRIP:
      if(!busy(GRIP)){liftTimed(1,PLACE_UP_MS);pickupState=RAISE_CLEAR;Serial.println("STEP: naik agar bebas dari balok.");}
      break;
    case RAISE_CLEAR:
      if(!lifting){preset(ARM,false);pickupState=ROTATE_FRONT;Serial.println("STEP: putar kembali ke depan.");}
      break;
    case ROTATE_FRONT:
      if(!busy(ARM)){pickupState=IDLE;topConfirmed=true;
        Serial.println("PICKUP_DONE: siklus timer selesai; keberhasilan memegang/menaruh balok belum diukur sensor.");}
      break;
  }
}

void command(char *s) {
  while(*s && isspace((unsigned char)*s))++s;
  size_t n=strlen(s);
  while(n && isspace((unsigned char)s[n-1]))s[--n]=0;
  for(size_t i=0;i<n;++i)s[i]=toupper((unsigned char)s[i]);
  if(!n)return;
  if(!strcmp(s,"HELP")){help();return;}
  if(!strcmp(s,"STATUS") || !strcmp(s,"?")){report();return;}
  if(!strcmp(s,"STOP") || !strcmp(s,"OFF")) {
    abortPickup();
    bool off=!strcmp(s,"OFF");
    for(int i=0;i<COUNT;++i){axes[i].target=axes[i].pulse;lastMotion[i]=millis();
      if(off){ledcWrite(axes[i].pin,0);axes[i].enabled=false;}}
    Serial.println(off?"Servo OFF: beban tidak ditahan.":"Tahan pulsa terakhir; posisi aktual tidak diukur.");return;
  }
  if(!strcmp(s,"ALIGN_FAIL")){abortPickup();return;}
  if(!strcmp(s,"ALIGN_OK")) {
    if(pickupState!=WAIT_ALIGN){Serial.println("ALIGN_OK ditolak: belum di tahap CHECK_BLOCK.");return;}
    uint32_t age=millis()-stateStarted;
    if(age>=ALIGN_TIMEOUT_MS){abortPickup();return;}
    if(age<ALIGN_SETTLE_MS){Serial.println("Tunggu kamera stabil, cek ulang lalu ALIGN_OK.");return;}
    preset(GRIP,true);pickupState=CLOSE_GRIP;
    Serial.println("STEP: menjepit. Konfirmasi operator/laptop diterima.");return;
  }
  if(!strcmp(s,"AMBIL")){startPickup();return;}
  if(pickupState!=IDLE){Serial.println("Siklus aktif; hanya STATUS, ALIGN_OK, ALIGN_FAIL, STOP/OFF.");return;}
  if(!strcmp(s,"TOP_OK")) {
    if(lifting || busy(GRIP) || busy(ARM)){Serial.println("Tunggu semua gerakan selesai.");return;}
    topConfirmed=true;Serial.println("Posisi atas dikonfirmasi operator, bukan sensor.");return;
  }
  if(!strncmp(s,"LUP ",4) || !strncmp(s,"LDOWN ",6)) {
    bool up=!strncmp(s,"LUP ",4);char *p=s+(up?4:6),*end;
    long ms=strtol(p,&end,10);
    if(end==p || *end || ms<10 || ms>5000 || lifting || busy(GRIP) || busy(ARM)) {
      Serial.println("ERR lift: durasi 10..5000 ms; tunggu diam.");return;
    }
    liftTimed(up?1:-1,(uint32_t)ms);return;
  }
  if(lifting){Serial.println("Lift aktif; STOP untuk menghentikan.");return;}
  if(!strcmp(s,"BUKA")){preset(GRIP,false);return;}
  if(!strcmp(s,"JEPIT")){preset(GRIP,true);return;}
  if(!strcmp(s,"DEPAN")){preset(ARM,false);return;}
  if(!strcmp(s,"BELAKANG")){preset(ARM,true);return;}
  if(!strcmp(s,"W")) {
    if(!storage || busy(GRIP) || busy(ARM)){Serial.println("Storage gagal atau servo masih bergerak.");return;}
    bool ok=true, saved=false;
    for(int i=0;i<COUNT;++i)if(axes[i].calibrated) {
      char k[12];snprintf(k,sizeof(k),"zero%d",i);ok &= prefs.putInt(k,axes[i].zeroUs)==4;
      snprintf(k,sizeof(k),"end%d",i);ok &= prefs.putInt(k,axes[i].endUs)==4;
      saved=true;
    }
    Serial.println(saved&&ok?"Kalibrasi tersimpan.":"Belum ada kalibrasi atau gagal simpan.");return;
  }
  int id=s[0]=='G'?GRIP:s[0]=='A'?ARM:-1;
  if(id<0){Serial.println("ERR perintah; HELP untuk bantuan.");return;}
  if(!strcmp(s+1,"0")){endpoint(id,false);return;}
  if(!strcmp(s+1,"180")){endpoint(id,true);return;}
  if(!strcmp(s+1,"+") || !strcmp(s+1,"-")) {
    move(id,(axes[id].enabled?axes[id].pulse:1500)+(s[1]=='+'?25:-25));return;
  }
  bool direct=!strncmp(s+1,"US ",3);
  if(!direct && s[1]!=' '){Serial.println("Format: G 90 atau GUS 1500.");return;}
  char *p=s+(direct?4:2), *end;
  long value=strtol(p,&end,10);
  if(end==p || *end || value<(direct?axes[id].lowUs:0) ||
    value>(direct?axes[id].highUs:180)){Serial.println("ERR nilai.");return;}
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
  storage=prefs.begin("gripper-dual",false);
  if(storage)for(int i=0;i<COUNT;++i){
    char k[12];snprintf(k,sizeof(k),"zero%d",i);int a=prefs.getInt(k,-1);
    snprintf(k,sizeof(k),"end%d",i);int b=prefs.getInt(k,-1);
    if(validEndpoints(i,a,b)){axes[i].zeroUs=a;axes[i].endUs=b;axes[i].calibrated=true;}
  }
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
