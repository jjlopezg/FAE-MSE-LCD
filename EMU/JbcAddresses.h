#pragma once
#include <stdint.h>

// Dos identidades en el mismo bus. No deducir el tipo solo de la direccion.
// Ventana de perifericos 10..1F: deliberadamente limitada al descubrimiento
// observado. Direcciones nuevas requieren HS FD/00, src12, DATA==destino.
struct JbcAddresses {
  uint8_t mse=0x13,fae=0x14,claimed=0,confirmed=0;
  static bool valid(uint8_t a) {return a>=0x10 && a<=0x1F;}
  void begin(uint8_t m,uint8_t f) {
    mse=valid(m)?m:0x13; fae=valid(f)&&f!=mse?f:(mse==0x14?0x13:0x14);
    claimed=confirmed=0;
  }
  uint8_t role(uint8_t a) const {return a==mse?1:(a==fae?2:0);}
  uint8_t claim(uint8_t a,bool allowNew) {
    if(!valid(a)) return 0;
    uint8_t r=role(a);
    if(!r && allowNew) {
      // Slots conocidos tienen preferencia. En un slot nuevo se presenta
      // primero MS, luego F2; la estacion elige su funcion por la identidad.
      if(!(claimed&1)) {mse=a;r=1;}
      else if(!(claimed&2)) {fae=a;r=2;}
    }
    if(r) claimed|=(r==1?1:2);
    return r;
  }
  void observe(uint8_t a,uint8_t ctrl,uint8_t len,const uint8_t *data) {
    const uint8_t r=role(a);
    const bool ms=r==1 && ((ctrl==0xB0 && len==0) ||
      (ctrl==0xB1 && len>=1 && data && data[0]<=1));
    const bool fe=r==2 && (((ctrl==0x30 || ctrl==0x34) && len==0) ||
      (ctrl==0x38 && len==2));
    if(ms || fe) {const uint8_t bit=r==1?1:2;claimed|=bit;confirmed|=bit;}
  }
};
