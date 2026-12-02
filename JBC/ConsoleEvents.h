#pragma once
#include <stdint.h>
enum ConsoleEventKind : uint8_t {
  CE_ADDR_CONFIRM,CE_ADDR_EXISTING,CE_ADDR_SAVED,CE_ADDR_FAILED,
  CE_TRIGGER,CE_LINK,CE_UART
};
struct ConsoleEvent {uint8_t kind,a,b;uint32_t value,detail;};
// Solo productor/consumidor en loop, nunca en ISR. FIFO acotada sin heap.
struct ConsoleEvents {
  ConsoleEvent queue[12]; uint8_t head=0,count=0; uint32_t omitted=0;
  bool push(uint8_t kind,uint8_t a=0,uint8_t b=0,uint32_t value=0,uint32_t detail=0) {
    if(count==12) {if(omitted!=UINT32_MAX)++omitted;return false;}
    queue[(head+count)%12]={kind,a,b,value,detail};++count;return true;
  }
  bool pop(ConsoleEvent &e) {
    if(!count)return false;
    e=queue[head];head=(head+1)%12;--count;return true;
  }
};
