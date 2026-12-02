#pragma once
#include <stdint.h>
// Complete SET mask, not toggle: repeated refreshes cannot invert an output.
// Volatile request, never written to EEPROM. Requires a live LCD heartbeat.
struct LocalControl {
  uint8_t mask=0, seq=0;
  uint32_t refreshed=0;
  bool accept(const uint8_t *p,uint32_t now) {
    if(p[2]!=9 || p[3]==0 || p[4]>3 || p[5]!=1 || p[6]!=0xC7)return false;
    for(uint8_t i=7;i<35;++i)if(p[i])return false;
    // A stale refresh cannot re-enable a request cancelled by reset/timeout.
    if(p[3]==seq && p[4]!=mask)return false;
    mask=p[4];seq=p[3];refreshed=now;return true;
  }
  void tick(uint32_t now) {if(mask && (uint32_t)(now-refreshed)>=1500UL)mask=0;}
  void clear(uint8_t bits) {mask &= (uint8_t)~bits;}
};
