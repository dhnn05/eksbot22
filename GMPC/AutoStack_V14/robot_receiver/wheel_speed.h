#pragma once
#include <Arduino.h>
#include <math.h>

// Kontrol kecepatan roda dalam tick/s. PWM open-loop tetap dipakai oleh teleop.
namespace wheelSpeed {
constexpr int PWM_LIMIT=185;
constexpr uint32_t PERIOD_MS=50;
struct WheelPI {
  float measured=0, integral=0;
  int previousSign=0;

  int update(int target,int feedforward,float dt) {
    const int sign=(target>0)-(target<0);
    if(sign!=previousSign){integral=0;previousSign=sign;}
    if(!sign)return 0;
    const float scale=max(60.f,(float)abs(target));
    const float error=(abs(target)-sign*measured)/scale;
    const float trial=constrain(integral+45.f*error*dt,-65.f,65.f);
    const float pwm=abs(feedforward)+24.f*error+trial;
    if((pwm>0 && pwm<PWM_LIMIT) || (pwm>=PWM_LIMIT && error<0) || (pwm<=0 && error>0))
      integral=trial;
    return sign*(int)lroundf(constrain(abs(feedforward)+24.f*error+integral,0.f,(float)PWM_LIMIT));
  }
};
WheelPI left,right;
uint32_t lastTime=0;
int32_t lastLeft=0,lastRight=0;
uint32_t lastEpoch=0;
bool initialized=false;

bool sample(uint32_t now,int32_t l,int32_t r,uint32_t epoch,float &dt) {
  if(!initialized || epoch!=lastEpoch){
    left=WheelPI{};right=WheelPI{};lastLeft=l;lastRight=r;lastTime=now;lastEpoch=epoch;
    initialized=true;return false;
  }
  uint32_t elapsed=now-lastTime;
  if(elapsed<PERIOD_MS)return false;
  dt=elapsed*.001f;
  left.measured=.55f*left.measured+.45f*(int32_t)((uint32_t)l-(uint32_t)lastLeft)/dt;
  right.measured=.55f*right.measured+.45f*(int32_t)((uint32_t)r-(uint32_t)lastRight)/dt;
  lastLeft=l;lastRight=r;lastTime=now;
  return true;
}
}
