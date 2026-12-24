#pragma once
#include <stdint.h>
struct RingConfig {
  uint8_t day=0, night=5, brightness=80, dim=15, autoNight=0, start=88, end=28, rotation=0;
};
inline uint16_t u16(const uint8_t *p) { return uint16_t(p[0]) | uint16_t(p[1])<<8; }
inline uint32_t u32(const uint8_t *p) { return uint32_t(u16(p)) | uint32_t(u16(p+2))<<16; }
inline bool configValid(const RingConfig &c) {
  return c.day<6 && c.night<6 && c.brightness>=5 && c.brightness<=100 && c.dim>=5 && c.dim<=100 &&
    c.autoNight<=1 && c.start<96 && c.end<96 && (c.rotation==0 || c.rotation==10 || c.rotation==30 || c.rotation==60);
}
inline bool decodeConfig(const uint8_t *p, unsigned n, uint32_t id, RingConfig &out) {
  if(n!=12 || p[0]!=3 || u32(p+1)!=id || p[5]&128 || p[11]) return false;
  RingConfig c; c.day=p[5]&7; c.night=(p[5]>>3)&7; c.autoNight=(p[5]>>6)&1;
  c.brightness=p[6]; c.dim=p[7]; c.start=p[8]; c.end=p[9]; c.rotation=p[10];
  if(!configValid(c)) return false;
  out=c; return true;
}
inline bool isNight(const RingConfig &c, int minute) {
  if(!c.autoNight || minute<0 || minute>=1440 || c.start==c.end) return false;
  int start=c.start*15, end=c.end*15;
  return start<end ? minute>=start && minute<end : minute>=start || minute<end;
}
inline uint8_t layoutNow(const RingConfig &c, bool night, uint32_t elapsedSeconds) {
  return night ? c.night : c.rotation ? (c.day + elapsedSeconds/c.rotation)%6 : c.day;
}
