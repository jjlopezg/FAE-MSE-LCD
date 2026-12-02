#pragma once
#include <stdint.h>
// Metadata del emulador; NO son las identidades del protocolo JBC.
namespace FirmwareInfo {
enum { Revision=23, Day=1, Month=12, Year=2026 };
inline void encode(uint8_t* p) {
  for(uint8_t i=0;i<16;++i)p[i]=0;
  p[0]=0xAA;p[1]=0x64;p[2]=1;p[3]=Revision;p[4]=Day;p[5]=Month;
  p[6]=Year&255;p[7]=Year>>8;p[8]=0x49;
  for(uint8_t i=0;i<15;++i)p[15]^=p[i];
}
}
