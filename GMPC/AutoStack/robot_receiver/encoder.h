#pragma once
#include <Arduino.h>

// Encoder kuadratur 2 roda (kanal A dan B), dihitung x4 lewat interrupt.
// Pin di bawah belum dipakai sketch lain. GPIO34..39 hanya input dan TIDAK punya
// pull-up internal: encoder harus berkeluaran push-pull (modul Hall/optik biasa)
// dan disuplai 3,3 V (jangan 5 V langsung ke pin ESP32).
namespace encoder {

const int LEFT_A=35, LEFT_B=32, RIGHT_A=34, RIGHT_B=36; // SP diasumsikan S_VP (VP)
// Balik tanda bila saat roda maju hitungannya justru turun.
const int LEFT_SIGN=+1, RIGHT_SIGN=-1;

struct Channel { int a, b; volatile int32_t count; volatile uint8_t last; };
Channel leftCh={LEFT_A,LEFT_B,0,0}, rightCh={RIGHT_A,RIGHT_B,0,0};

// Indeks = (state lama << 2) | state baru, state = (A << 1) | B. Lompatan tidak valid = 0.
DRAM_ATTR const int8_t STEP[16]={0,+1,-1,0, -1,0,0,+1, +1,0,0,-1, 0,-1,+1,0};

void IRAM_ATTR onEdge(void *arg) {
  Channel *c=static_cast<Channel*>(arg);
  uint8_t now=(digitalRead(c->a)<<1)|digitalRead(c->b);
  c->count=c->count+STEP[(c->last<<2)|now];
  c->last=now;
}
void attach(Channel &c) {
  pinMode(c.a,INPUT);pinMode(c.b,INPUT);
  c.last=(digitalRead(c.a)<<1)|digitalRead(c.b);
  attachInterruptArg(c.a,onEdge,&c,CHANGE);
  attachInterruptArg(c.b,onEdge,&c,CHANGE);
}
void begin() {attach(leftCh);attach(rightCh);}
int32_t left()  {return LEFT_SIGN*leftCh.count;}
int32_t right() {return RIGHT_SIGN*rightCh.count;}
uint32_t epoch=0;
void reset() {leftCh.count=0;rightCh.count=0;++epoch;}

} // namespace encoder
