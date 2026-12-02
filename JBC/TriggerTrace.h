#pragma once
#include <stdint.h>
static const uint32_t TRIGGER_POST_MS=1000UL;
struct TriggerTraceEntry {
  uint32_t first,last,repeats,maxGap;
  uint8_t value,len,second,src,dst,fid,before,after;
};
// Series consecutivas de comandos B1 ya validados. No es una captura de bytes RAW.
struct TriggerTrace {
  TriggerTraceEntry live[8],saved[12];
  uint8_t head=0,count=0,used=0,preCount=0,line=0;
  bool active=false,collecting=false,onSeen=false,offSeen=false;
  uint32_t sequence=0,id=0,at=0,skipped=0,postOmitted=0,lastOn=0,lastOff=0;
  static bool matches(const TriggerTraceEntry &e,uint8_t v,uint8_t len,uint8_t second,
                      uint8_t src,uint8_t dst,uint8_t before,uint8_t after) {
    return e.value==v && e.len==len && e.second==second && e.src==src && e.dst==dst &&
           e.after==before && e.after==after && e.repeats!=UINT32_MAX;
  }
  static void extend(TriggerTraceEntry &e,uint32_t now,uint8_t fid) {
    const uint32_t gap=(uint32_t)(now-e.last);
    if(gap>e.maxGap)e.maxGap=gap;
    e.last=now;e.fid=fid;++e.repeats;
  }
  void record(uint32_t now,uint8_t v,uint8_t len,uint8_t second,uint8_t src,
              uint8_t dst,uint8_t fid,uint8_t before,uint8_t after) {
    if(v==1){onSeen=true;lastOn=now;}
    if(v==0){offSeen=true;lastOff=now;}
    const TriggerTraceEntry entry={now,now,1,0,v,len,second,src,dst,fid,before,after};
    const uint8_t previous=(head+count+7)%8;
    if(count && matches(live[previous],v,len,second,src,dst,before,after))extend(live[previous],now,fid);
    else {
      if(count<8){live[(head+count)%8]=entry;++count;}
      else {live[head]=entry;head=(head+1)%8;}
    }
    // No incluir datos llegados fuera de la ventana aunque loop cierre despues.
    if(!active || !collecting || (uint32_t)(now-at)>=TRIGGER_POST_MS)return;
    if(postOmitted) {if(postOmitted!=UINT32_MAX)++postOmitted;return;}
    if(used>preCount && matches(saved[used-1],v,len,second,src,dst,before,after))extend(saved[used-1],now,fid);
    else if(used<12)saved[used++]=entry;
    else if(postOmitted!=UINT32_MAX)++postOmitted;
  }
  bool begin(uint32_t now) {
    ++sequence;
    if(active){if(skipped!=UINT32_MAX)++skipped;return false;}
    active=collecting=true;at=now;id=sequence;skipped=postOmitted=0;line=0;
    preCount=used=count;
    for(uint8_t i=0;i<count;++i)saved[i]=live[(head+i)%8];
    return true;
  }
};
static_assert(sizeof(TriggerTrace)<=560,"Trigger capture RAM budget exceeded");
