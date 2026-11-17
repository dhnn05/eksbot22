/* MG995 + pengangkat belt; ESP32 klasik, Arduino-ESP32 3.x.
   Sketch uji mandiri via USB langsung ke ESP32 robot (bukan ESP-NOW).
   U/D: lift 300ms. M: tengah. F/B: posisi depan/belakang.
   +/-: ubah pulsa servo 25us. A/Z: catat depan/belakang. Angka 0..180: sudut terkalibrasi. W: simpan.
   S: stop lift dan hentikan perubahan target servo (tetap menahan posisi).
   X: stop lift + matikan pulsa servo (beban servo bisa jatuh).
   ?: status. R: reset endpoint ke 1000/2000us di RAM, W untuk simpan.
   Kalibrasi horn tanpa beban. Ukur 180 derajat; kode tidak mengukur sudut.
   Jangan terus memperluas pulsa bila servo berdengung/menabrak batas.
*/
#include <Arduino.h>
#include <Preferences.h>

const int SERVO_PIN=17;
const int LIFT_ENA=15, LIFT_IN1=2, LIFT_IN2=5;
const int UNUSED_IN3=18, UNUSED_IN4=19;
const int LIFT_POLARITY=1; // Ganti -1 jika naik/turun terbalik.
const int LIFT_PWM=178;
const uint32_t UP_MS=300, DOWN_MS=300;
// Batas software untuk kalibrasi, BUKAN jaminan batas aman servo aktual.
// Mulai konservatif (600..2400); perlebar hanya jika perlu dan servo tidak berdengung.
const int PULSE_MIN=500, PULSE_MAX=2600;
const int CAL_STEP_US=25, SLEW_STEP_US=25;
const uint32_t SLEW_INTERVAL_MS=20, SETTLE_MS=1000;

Preferences prefs;
bool ready=false, storageOK=false, lifting=false, servoOn=false;
bool slewing=false, settling=false;
int frontUs=1000, backUs=2000, pulseUs=1500, targetUs=1500;
uint32_t liftStarted=0, liftDuration=0, lastSlew=0, settleStarted=0;

void status() {
  Serial.printf("Pulse=%d target=%d | depan=%d belakang=%d | servo=%s\n",
    pulseUs,targetUs,frontUs,backUs,servoOn?"ON":"OFF");
}
void writePulse(int us) {
  uint32_t duty=((uint32_t)us*16384UL+10000UL)/20000UL;
  ledcWrite(SERVO_PIN,duty);
}
void stopLift() {
  ledcWrite(LIFT_ENA,0);
  digitalWrite(LIFT_IN1,LOW);digitalWrite(LIFT_IN2,LOW);
  lifting=false;
}
void moveLift(int direction) {
  if(lifting || slewing || settling) {Serial.println("Tunggu gerakan selesai.");return;}
  int dir=direction*LIFT_POLARITY;
  digitalWrite(LIFT_IN1,dir>0?HIGH:LOW);
  digitalWrite(LIFT_IN2,dir<0?HIGH:LOW);
  liftDuration=direction>0?UP_MS:DOWN_MS;
  liftStarted=millis();lifting=true;
  ledcWrite(LIFT_ENA,LIFT_PWM);
  Serial.println(direction>0?"NAIK":"TURUN");
}
void requestPulse(int us) {
  if(lifting) {Serial.println("Stop motor dulu sebelum putar arm.");return;}
  if(slewing || settling) {Serial.println("Tunggu servo; S untuk hentikan perubahan target.");return;}
  us=constrain(us,PULSE_MIN,PULSE_MAX);
  if(!servoOn) {
    // Posisi mekanis saat boot tidak diketahui. Pulsa pertama ke tengah.
    pulseUs=1500;writePulse(pulseUs);servoOn=true;
  }
  targetUs=us;lastSlew=millis();
  slewing=(targetUs!=pulseUs);
  settling=!slewing;settleStarted=millis();
  Serial.printf("Target pulsa %d us\n",targetUs);
}
void stopAll(bool releaseServo) {
  stopLift();targetUs=pulseUs;slewing=false;
  if(releaseServo) {
    ledcWrite(SERVO_PIN,0);servoOn=false;settling=false;
    Serial.println("Output servo OFF: tidak menahan beban.");
  } else {
    settling=servoOn;settleStarted=millis();
    Serial.println("Motor stop; servo menahan pulsa terakhir, posisi aktual tidak diukur.");
  }
}
bool endpointsValid(int a,int b) {
  return a>=PULSE_MIN && a<=PULSE_MAX && b>=PULSE_MIN && b<=PULSE_MAX && abs(a-b)>=100;
}
void recordEndpoint(bool front) {
  if(!servoOn || lifting || slewing || settling) {Serial.println("Tunggu servo diam dulu.");return;}
  if(front) frontUs=pulseUs;else backUs=pulseUs;
  status();Serial.println("Tercatat di RAM. W untuk simpan permanen.");
}
void setup() {
  Serial.begin(115200);
  const int wheelPins[]={33,25,26,27,14,12};
  for(int pin:wheelPins){pinMode(pin,OUTPUT);digitalWrite(pin,LOW);}
  const int pins[]={LIFT_ENA,LIFT_IN1,LIFT_IN2,UNUSED_IN3,UNUSED_IN4,SERVO_PIN};
  for(int pin:pins){pinMode(pin,OUTPUT);digitalWrite(pin,LOW);}
  if(!ledcAttachChannel(LIFT_ENA,1000,8,0)){Serial.println("ERR PWM MOTOR");return;}
  ledcWrite(LIFT_ENA,0);
  if(!ledcAttachChannel(SERVO_PIN,50,14,2)){Serial.println("ERR PWM SERVO");return;}
  ledcWrite(SERVO_PIN,0);
  storageOK=prefs.begin("gripper-arm",false);
  if(storageOK) {
    int a=prefs.getInt("front",1000), b=prefs.getInt("back",2000);
    if(endpointsValid(a,b)){frontUs=a;backUs=b;}
  }
  ready=true;
  Serial.println("U/D lift | M tengah | F/B arm | +/- pulsa | A/Z endpoint | W simpan | S stop | X lepas | ? status");
  Serial.println("Serial Monitor: Newline, 115200 baud. Sudut 0..180; A/Z catat endpoint. Kalibrasi tanpa beban: M lalu +/- bertahap. Jangan paksa batas mekanis.");
  if(!storageOK)Serial.println("Penyimpanan tidak tersedia; kalibrasi hanya RAM.");
  status();
}
// Satu perintah per baris. Parser tidak memblokir timer motor.
char lineBuffer[24];
uint8_t lineLength=0;
bool lineOverflow=false;

void processCommand(char *line) {
  while(*line==' ' || *line=='\t')++line;
  size_t n=strlen(line);
  while(n && (line[n-1]==' ' || line[n-1]=='\t'))line[--n]='\0';
  if(!n)return;
  if(line[0]>='0' && line[0]<='9') {
    char *end;
    long angle=strtol(line,&end,10);
    if(*end || angle<0 || angle>180) {
      Serial.println("Sudut harus bilangan bulat 0..180.");return;
    }
    int us=frontUs+((long)(backUs-frontUs)*angle)/180;
    Serial.printf("Sudut perintah %ld -> %d us (sudut fisik perlu kalibrasi)\n",angle,us);
    requestPulse(us);return;
  }
  if(n!=1){Serial.println("Perintah tidak dikenal.");return;}
  char c=line[0];if(c>='a' && c<='z')c-='a'-'A';
  switch(c) {
      case 'U':moveLift(1);break;
      case 'D':moveLift(-1);break;
      case 'S':stopAll(false);break;
      case 'X':stopAll(true);break;
      case 'M':requestPulse(1500);break;
      case 'F':requestPulse(frontUs);break;
      case 'B':requestPulse(backUs);break;
      case '+':requestPulse((servoOn?pulseUs:1500)+CAL_STEP_US);break;
      case '-':requestPulse((servoOn?pulseUs:1500)-CAL_STEP_US);break;
      case 'A':recordEndpoint(true);break;
      case 'Z':recordEndpoint(false);break;
      case 'W':
        if(!lifting && !slewing && !settling && storageOK && endpointsValid(frontUs,backUs)) {
          bool ok1=prefs.putInt("front",frontUs)==sizeof(int32_t);
          bool ok2=prefs.putInt("back",backUs)==sizeof(int32_t);
          Serial.println(ok1&&ok2?"Endpoint tersimpan.":"Gagal menyimpan seluruh endpoint.");
        } else Serial.println("Gagal simpan: tunggu diam, cek endpoint/storage.");
        break;
      case 'R':
        if(!lifting && !slewing && !settling){frontUs=1000;backUs=2000;status();}
        else Serial.println("Tunggu diam dulu.");
        break;
      case '?':status();break;
      default:break;
    }
}

void loop() {
  if(!ready){delay(10);return;}
  uint32_t now=millis();
  if(lifting && now-liftStarted>=liftDuration){stopLift();Serial.println("Timer lift selesai.");}
  if(slewing && now-lastSlew>=SLEW_INTERVAL_MS) {
    lastSlew=now;
    int delta=targetUs-pulseUs;
    if(abs(delta)<=SLEW_STEP_US)pulseUs=targetUs;
    else pulseUs+=(delta>0?SLEW_STEP_US:-SLEW_STEP_US);
    writePulse(pulseUs);
    if(pulseUs==targetUs){slewing=false;settling=true;settleStarted=now;}
  }
  if(settling && now-settleStarted>=SETTLE_MS){settling=false;Serial.println("Waktu tunggu selesai; periksa sudut fisik.");}
  // Batasi pembacaan supaya timer lift tetap diperiksa setiap loop.
  for(int budget=0;budget<32 && Serial.available();++budget) {
    char c=Serial.read();
    if(c=='\n' || c=='\r') {
      if(lineOverflow) Serial.println("Perintah terlalu panjang; diabaikan.");
      else {lineBuffer[lineLength]='\0';processCommand(lineBuffer);}
      lineLength=0;lineOverflow=false;
    } else if(!lineOverflow) {
      if(lineLength<sizeof(lineBuffer)-1)lineBuffer[lineLength++]=c;
      else lineOverflow=true;
    }
  }

  delay(1);
}
