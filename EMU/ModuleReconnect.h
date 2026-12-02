#pragma once
#include <stdint.h>

// Diagnostic only. No EEPROM, global UART reset, or FAE state changes.
struct ModuleReconnect {
  enum Phase : uint8_t { NORMAL=0, SILENT=1, WAIT_ID=2, WAIT_RELEASE=3, READY=4 };
  uint8_t phase=NORMAL,target=0,reportLine=3;
  uint32_t deadline=0;
  uint16_t ignored=0,hs=0,fw=0,id=0,blockedOn=0,faeFrames=0;
  static void count(uint16_t &n){if(n!=65535)++n;}
  bool silent() const{return phase==SILENT;}
  bool blocksOutput() const{return phase==SILENT || phase==WAIT_ID || phase==WAIT_RELEASE;}
  bool start(uint32_t now,uint8_t seconds,uint8_t mode){
    if(silent() || seconds<5 || seconds>60 || mode>1)return false;
    phase=SILENT;target=mode;deadline=now+(uint32_t)seconds*1000UL;
    ignored=hs=fw=id=blockedOn=faeFrames=0;reportLine=0;return true;
  }
  bool tick(uint32_t now){
    if(!silent() || (int32_t)(now-deadline)<0)return false;
    phase=WAIT_ID;reportLine=0;return true;
  }
  void observe(uint8_t ctrl,bool handshake){
    if(phase==NORMAL || silent())return;
    if(handshake)count(hs);
    if(ctrl==0x21 || ctrl==0x1e){
      uint16_t &n=ctrl==0x21?fw:id;count(n);
      if(n==1)reportLine=0;
      if(phase==WAIT_ID){phase=WAIT_RELEASE;reportLine=0;}
    }
  }
  bool trigger(uint8_t value){
    if(phase==WAIT_RELEASE && value==0){phase=READY;reportLine=0;}
    if(blocksOutput() && value==1)count(blockedOn);
    return !blocksOutput();
  }
};
