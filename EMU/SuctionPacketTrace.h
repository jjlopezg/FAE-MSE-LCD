#pragma once
#include <stdint.h>

struct SuctionPacketEntry {
  uint32_t at;
  uint8_t src,dst,fid,ctrl,len,n,reason,gate,state,data[4];
};
// Small, bounded decoded-packet capture; not a raw-wire sniffer.
// Eight PRE samples, twelve POST slots, four reserved for B1/rejections.
struct SuctionPacketTrace {
  enum Reason : uint8_t { PK_OK=0,PK_BCC=1,PK_LENGTH=2,PK_RESTART=3,PK_ESCAPE=4,PK_OVERFLOW=5,PK_SHAPE=6,PK_STALE=7,PK_PENDING=8 };
  SuctionPacketEntry live[8],saved[20];
  uint32_t at=0,id=0,skipped=0;
  uint16_t droppedNormal=0,droppedImportant=0;
  uint8_t head=0,count=0,used=0,pre=0,line=0;
  bool active=false,collecting=false;
  static void increment(uint16_t &v){if(v!=65535)++v;}
  void record(uint32_t now,const uint8_t *p,uint8_t n,uint8_t reason,
              uint8_t address,uint8_t gate,uint8_t state){
    if(!p || !n)return;
    const uint8_t dst=n>1?p[1]:255,ctrl=n>3?p[3]:255;
    if(reason==PK_OK && dst!=address && ctrl!=0xB1)return;
    SuctionPacketEntry e={};e.at=now;e.src=p[0];e.dst=dst;e.ctrl=ctrl;
    e.fid=n>2?p[2]:255;e.len=n>4?p[4]:255;e.n=n;e.reason=reason;
    e.gate=gate;e.state=state;
    for(uint8_t i=0;i<4;++i)e.data[i]=n>5+i?p[5+i]:255;
    if(count<8)live[(head+count++)%8]=e;
    else {live[head]=e;head=(head+1)%8;}
    if(!active || !collecting || (uint32_t)(now-at)>=1000UL)return;
    const bool important=ctrl==0xB1 || reason!=PK_OK;
    if(used>=20 || (!important && used-pre>=8)){
      if(important)increment(droppedImportant);else increment(droppedNormal);
      return;
    }
    saved[used++]=e;
  }
  bool begin(uint32_t now,uint32_t sequence){
    if(active){if(skipped!=UINT32_MAX)++skipped;return false;}
    active=collecting=true;at=now;id=sequence;line=0;skipped=0;
    droppedNormal=droppedImportant=0;pre=used=count;
    for(uint8_t i=0;i<count;++i)saved[i]=live[(head+i)%8];
    return true;
  }
  void tick(uint32_t now){if(active && collecting && (uint32_t)(now-at)>=1000UL)collecting=false;}
};
static_assert(sizeof(SuctionPacketTrace)<=640,"Packet capture RAM budget exceeded");
