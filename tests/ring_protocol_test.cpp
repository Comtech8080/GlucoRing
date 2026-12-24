#include "../glucoring/RingProtocol.h"
#include <cassert>
int main() {
  RingConfig c;
  uint8_t p[]={3,0x78,0x56,0x34,0x12,1|(5<<3)|64,80,15,88,28,30,0};
  assert(decodeConfig(p,12,0x12345678,c));
  assert(c.day==1 && c.night==5 && c.rotation==30);
  assert(!decodeConfig(p,12,0x12345679,c));
  assert(!decodeConfig(p,11,0x12345678,c));
  assert(isNight(c,1320) && isNight(c,419) && !isNight(c,420));
  assert(!isNight(c,-1));
  assert(layoutNow(c,false,30)==2 && layoutNow(c,true,30)==5);
  p[6]=0; assert(!decodeConfig(p,12,0x12345678,c));
  c.start=32;c.end=40; assert(isNight(c,500) && !isNight(c,300));
  c.end=c.start;assert(!isNight(c,500));
}
