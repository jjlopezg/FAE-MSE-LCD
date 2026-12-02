// Entrada de consola con almacenamiento fijo. No utiliza String ni memoria dinamica.
#pragma once
#include <stdint.h>
#include <stddef.h>

struct ConsoleLine {
  char text[64];
  uint8_t length = 0;
  bool overflow = false;
  enum Result { NONE, READY, TOO_LONG };
  // Normaliza texto; CR/LF cierra linea. Si desborda, descarta hasta Intro sin ejecutar la cola.
  Result feed(char c) {
    if (c == '\r' || c == '\n') {
      if (overflow) {
        length = 0;
        overflow = false;
        return TOO_LONG;
      }
      while (length && text[length - 1] == ' ')
        --length;
      text[length] = 0;
      const bool ready = length != 0;
      length = 0;
      return ready ? READY : NONE;
    }
    if (overflow)
      return NONE;
    if (c == '\b' || c == 127) {
      if (length)
        --length;
      return NONE;
    }
    if (c == '\t')
      c = ' ';
    if (c < 32 || c > 126)
      return NONE;
    if (c == ' ' && (!length || text[length - 1] == ' '))
      return NONE;
    if (c >= 'A' && c <= 'Z')
      c += 'a' - 'A';
    if (length >= sizeof(text) - 1) {
      overflow = true;
      return NONE;
    }
    text[length++] = c;
    return NONE;
  }
};
