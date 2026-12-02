// Estado de trabajo FAE y su retardo. Solo se instancia una toma en esta version.
#pragma once
#include <stdint.h>

struct FaeIntake {
  bool request = false, tail = false, on = false;
  uint32_t deadline = 0;
  // ON cancela retardo; solo la transicion ON->OFF lo inicia. OFF repetido no lo prolonga.
  void set(bool active, uint32_t now, uint16_t seconds) {
    if (active) {
      request = true;
      tail = false;
      deadline = 0;
    } else if (request) {
      request = false;
      tail = seconds != 0;
      deadline = tail ? now + (uint32_t)seconds * 1000UL : 0;
    }
  }
  // Resuelve orden, continuo y retardo con comparacion tolerante a rollover de millis().
  void tick(uint32_t now, bool continuous = false) {
    if (continuous || request) {
      tail = false;
      deadline = 0;
    } else if (tail && (int32_t)(now - deadline) >= 0) {
      tail = false;
      deadline = 0;
    }
    on = continuous || request || tail;
  }

  // Borra orden, retardo y salida logica; el adaptador actualiza despues el hardware.
  void reset() {
    request = tail = on = false;
    deadline = 0;
  }
};
