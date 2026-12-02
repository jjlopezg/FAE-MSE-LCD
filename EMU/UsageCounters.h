// Contadores locales totales/parciales con journal EEPROM. FAE solo trabajo.
#pragma once
#include <stdio.h>
static const uint16_t COUNTER_BASE = 640;
static const uint8_t COUNTER_SLOTS = 16, COUNTER_STRIDE = 96;
// value: [0] encendido, [1] reposo, [2] trabajo/succion, [3] purga MSE/reservado FAE, [4] ciclos.
// Los cuatro primeros campos estan en segundos; el ultimo es un contador de ciclos.
struct UsageValues {
  uint32_t value[5];
};
#pragma pack(push, 1)
struct UsageRecord {
  uint8_t magic0, magic1, version, reserved;
  uint32_t sequence;
  // Primer indice: 0 MSE / 1 FAE. Segundo: 0 total / 1 parcial.
  UsageValues bank[2][2];
  uint16_t crc;
};
#pragma pack(pop)
static_assert(sizeof(UsageRecord) == 90, "Counter record layout");
static_assert(COUNTER_BASE >= FILTER_EEPROM_BASE + FILTER_SLOTS * FILTER_STRIDE,
              "Counter/filter overlap");
static_assert(COUNTER_BASE + COUNTER_SLOTS * COUNTER_STRIDE <= 4096, "Counter EEPROM overflow");
static UsageRecord usage, usage_snapshot;
static uint16_t usage_fraction[2][2][4];
static uint32_t usage_last_ms, usage_checkpoint_ms, usage_save_after;
static uint32_t usage_revision = 1, usage_saved_revision = 0, usage_snapshot_revision;
static uint8_t usage_mode[2] = {1, 1}, usage_slot = COUNTER_SLOTS - 1, usage_write_slot,
               usage_write_step;
static bool usage_ready = false, usage_dirty = false, usage_runtime_dirty = false,
            usage_writing = false, usage_failed = false;
static bool usage_loaded = false;
static bool usage_reply_pending = false, usage_reset_wait = false, usage_reset_seen = false;
static uint8_t usage_reply_module, usage_reply_bank, usage_reply_seq, usage_reply_status;
static uint8_t usage_reset_module, usage_reset_seq;
static uint32_t usage_reset_target;
static uint8_t usage_console_line = 255, usage_console_module = 2;

// CRC del registro de contadores excluyendo el propio campo CRC.
static uint16_t usage_crc(const UsageRecord &r) {
  const uint8_t *p = (const uint8_t *)&r;
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < sizeof(r) - 2; ++i) {
    crc ^= (uint16_t)p[i] << 8;
    for (uint8_t b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}
// Rechaza registros corruptos o parciales mayores que sus totales.
static bool usage_valid(const UsageRecord &r) {
  if (r.magic0 != 'U' || r.magic1 != 'C' || r.version != 1 || r.reserved || r.crc != usage_crc(r))
    return false;
  for (uint8_t m = 0; m < 2; ++m)
    for (uint8_t k = 0; k < 5; ++k)
      if (r.bank[m][1].value[k] > r.bank[m][0].value[k])
        return false;
  return true;
}
// Suma con saturacion en UINT32_MAX para evitar desbordamiento de los contadores.
static void usage_add(uint32_t &value, uint32_t amount) {
  value = UINT32_MAX - value < amount ? UINT32_MAX : value + amount;
}
// Acumula segundos y guarda la fraccion de milisegundos para no perder pulsos cortos.
static void usage_seconds(uint8_t m, uint8_t b, uint8_t k, uint32_t seconds, uint16_t fraction) {
  uint16_t f = usage_fraction[m][b][k] + fraction;
  if (f >= 1000) {
    f -= 1000;
    ++seconds;
  }
  usage_fraction[m][b][k] = f;
  usage_add(usage.bank[m][b].value[k], seconds);
}
// Carga el tiempo al estado anterior y cuenta ciclos al entrar en trabajo.
static void usage_advance(uint32_t now, uint8_t mseMode, uint8_t faeMode) {
  const uint32_t elapsed = now - usage_last_ms;
  usage_last_ms = now;
  const uint32_t sec = elapsed / 1000UL;
  const uint16_t frac = (uint16_t)(elapsed % 1000UL);
  const uint8_t next[2] = {mseMode, faeMode};
  for (uint8_t m = 0; m < 2; ++m) {
    for (uint8_t b = 0; b < 2; ++b) {
      usage_seconds(m, b, 0, sec, frac);
      usage_seconds(m, b, usage_mode[m], sec, frac);

      if (next[m] == 2 && usage_mode[m] != 2)
        usage_add(usage.bank[m][b].value[4], 1);
    }
    if (next[m] == 2 && usage_mode[m] != 2) {
      ++usage_revision;
      usage_dirty = true;
      usage_save_after = now + 1500UL;
    }
    usage_mode[m] = next[m];
  }
  if (elapsed)
    usage_runtime_dirty = true;
}
// MSE y FAE usan habilitacion logica, nunca el nivel instantaneo PWM.
static void counters_sync() {
  if (!usage_ready)
    return;
  const bool pump = g_pump_on;
  const uint8_t mse = pump ? (g_trg_state == TRG_POSTPURGE ? 3 : 2) : 1;

  usage_advance(millis(), mse, g_fan_enabled ? 2 : 1);
}
// Recupera la secuencia valida mas reciente; conserva formato y zona EEPROM.
static void counters_load() {
  bool found = false;
  for (uint8_t slot = 0; slot < COUNTER_SLOTS; ++slot) {
    UsageRecord r;
    EEPROM.get(COUNTER_BASE + (uint16_t)slot * COUNTER_STRIDE, r);
    if (usage_valid(r) && (!found || (int32_t)(r.sequence - usage.sequence) > 0)) {
      usage = r;
      usage_slot = slot;
      found = true;
    }
  }
  if (!found) {
    memset(&usage, 0, sizeof(usage));
    usage.magic0 = 'U';
    usage.magic1 = 'C';
    usage.version = 1;
    usage_dirty = true;
    usage_save_after = millis() + 1500UL;
  } else
    usage_saved_revision = usage_revision;
  memset(usage_fraction, 0, sizeof(usage_fraction));
  usage_loaded = found;
  usage_ready = true;
  usage_last_ms = 0;
  usage_checkpoint_ms = millis();

  counters_sync();
}
// Solicita un checkpoint de los datos de uso actuales.
static void counters_checkpoint() {
  counters_sync();
  usage_dirty = true;
  usage_save_after = millis();
}
// Borra solo parciales del modulo; conserva totales e historiales de filtros.
static void counters_reset_partial(uint8_t module) {
  counters_sync();
  memset(&usage.bank[module][1], 0, sizeof(UsageValues));
  memset(usage_fraction[module][1], 0, sizeof(usage_fraction[module][1]));
  ++usage_revision;
  usage_dirty = true;
  usage_failed = false;
  usage_save_after = millis();
}
// Encola una respuesta AA60 para la peticion LCD identificada por secuencia.
static void counters_reply(uint8_t m, uint8_t b, uint8_t seq, uint8_t status) {
  usage_reply_module = m;
  usage_reply_bank = b;
  usage_reply_seq = seq;
  usage_reply_status = status;
  usage_reply_pending = true;
}
// Lectura o borrado parcial con comprobacion de modulo, banco y duplicados.
static void counters_lcd_command(const uint8_t *p) {
  if (p[4] > 1 || p[5] > 1)
    return;
  if (p[2] == 7) {
    if (!usage_reset_wait)
      usage_reset_seen = false;
    counters_reply(p[4], p[5], p[3], 0);
    return;
  }
  if (p[2] != 8 || p[5] != 1 || p[6] != 'C' || p[7] != 'P')
    return;
  if (usage_reset_seen && p[3] == usage_reset_seq && p[4] == usage_reset_module) {
    counters_reply(p[4], 1, p[3], usage_reset_wait ? 1 : (usage_failed ? 2 : 0));
    return;
  }
  if (usage_reset_wait) {
    counters_reply(p[4], 1, p[3], 3);
    return;
  }
  counters_reset_partial(p[4]);
  usage_reset_seen = true;
  usage_reset_wait = true;
  usage_reset_module = p[4];
  usage_reset_seq = p[3];
  usage_reset_target = usage_revision;
  counters_reply(p[4], 1, p[3], 1);
}
// Journal por bytes: invalidar magic, datos/CRC y confirmar magic al final.
static void counters_persist_task(bool otherBusy) {
  if (otherBusy || !eeprom_is_ready())
    return;
  const uint32_t now = millis();
  if ((uint32_t)(now - usage_checkpoint_ms) >= 300000UL) {
    usage_checkpoint_ms = now;
    if (usage_runtime_dirty) {
      usage_dirty = true;
      usage_save_after = now;
    }
  }
  if (!usage_writing) {
    if (!usage_dirty || (int32_t)(now - usage_save_after) < 0)
      return;
    usage_dirty = false;
    usage_runtime_dirty = false;
    usage_failed = false;
    usage_snapshot = usage;
    usage_snapshot.sequence = usage.sequence + 1;
    usage_snapshot.crc = usage_crc(usage_snapshot);
    usage_snapshot_revision = usage_revision;
    usage_write_slot = (usage_slot + 1) % COUNTER_SLOTS;
    usage_write_step = 0;
    usage_writing = true;
  }
  const uint16_t address = COUNTER_BASE + (uint16_t)usage_write_slot * COUNTER_STRIDE;
  const uint8_t *bytes = (const uint8_t *)&usage_snapshot;

  if (usage_write_step < 2)
    EEPROM.update(address + usage_write_step, 0);
  else if (usage_write_step < sizeof(UsageRecord))
    EEPROM.update(address + usage_write_step, bytes[usage_write_step]);
  else if (usage_write_step < sizeof(UsageRecord) + 2)
    EEPROM.update(address + usage_write_step - sizeof(UsageRecord),
                  bytes[usage_write_step - sizeof(UsageRecord)]);
  else {
    UsageRecord verify;
    EEPROM.get(address, verify);
    usage_failed = !usage_valid(verify) || memcmp(&verify, &usage_snapshot, sizeof(verify));
    if (!usage_failed) {
      usage_slot = usage_write_slot;
      usage.sequence = verify.sequence;
      usage_saved_revision = usage_snapshot_revision;
    }
    usage_writing = false;
    if (usage_reset_wait &&
        (usage_failed || (int32_t)(usage_saved_revision - usage_reset_target) >= 0)) {
      usage_reset_wait = false;
      counters_reply(usage_reset_module, 1, usage_reset_seq, usage_failed ? 2 : 0);
    }
    return;
  }
  ++usage_write_step;
}
// Codifica little-endian para los grupos decimales compatibles con 4DGL de 16 bits.
static void counters_put16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
// Envia AA60 completo solo cuando cabe; no trunca valores uint32 a una palabra LCD.
static void counters_lcd_task() {
  if (!usage_reply_pending || JbcUart.available() || Serial3.availableForWrite() < 40)
    return;
  counters_sync();
  const uint8_t m = usage_reply_module, b = usage_reply_bank;
  uint8_t p[40] = {0xAA, 0x60, 1, m, b, usage_reply_seq, usage_reply_status};
  if (p[6] == 0 && usage_failed)
    p[6] = 2;
  p[7] = (m == 0 ? 1 : 0) | (usage_dirty || usage_runtime_dirty || usage_writing ? 2 : 0) |
         (usage_loaded ? 4 : 0);
  for (uint8_t k = 0; k < 5; ++k) {
    const uint32_t v = usage.bank[m][b].value[k];
    uint8_t *target = p + 8 + k * 6;
    if (k == 4) {
      counters_put16(target, (uint16_t)(v / 1000000UL));
      counters_put16(target + 2, (uint16_t)(v / 1000UL % 1000UL));
      counters_put16(target + 4, (uint16_t)(v % 1000UL));
    } else {
      const uint32_t hours = v / 3600UL;
      counters_put16(target, (uint16_t)(hours / 1000UL));
      counters_put16(target + 2, (uint16_t)(hours % 1000UL));
      counters_put16(target + 4, (uint16_t)(v % 3600UL));
    }
  }
  for (uint8_t i = 0; i < 39; ++i)
    p[39] ^= p[i];
  Serial3.write(p, sizeof(p));
  usage_reply_pending = false;
}
// Expone consulta, checkpoint y borrado parcial; los totales no se borran por CLI.
static bool counters_cli(const char *cmd) {
  if (!strncmp(cmd, "counters reset ", 15)) {
    const char *name = cmd + 15;
    uint8_t m;
    if (!strcmp(name, "mse"))
      m = 0;
    else if (!strcmp(name, "fae"))
      m = 1;
    else
      return false;
    if (usage_reset_wait)
      return true;
    counters_reset_partial(m);
    usage_console_module = m;
    usage_console_line = 0;
    return true;
  }
  if (!strcmp(cmd, "counters save")) {
    counters_checkpoint();
    usage_console_module = 2;
    usage_console_line = 20;
    return true;
  }
  if (!strcmp(cmd, "counters") || !strcmp(cmd, "counters all"))
    usage_console_module = 2;
  else if (!strcmp(cmd, "counters mse"))
    usage_console_module = 0;
  else if (!strcmp(cmd, "counters fae"))
    usage_console_module = 1;
  else
    return false;
  counters_sync();
  usage_console_line = 0;
  return true;
}
// Emite una linea si hay espacio USB; omite el campo FAE reservado.
static void counters_console_task(bool blocked) {
  if (blocked || JbcUart.available() || usage_console_line == 255)
    return;
  const uint8_t limit = usage_console_module < 2 ? 10 : 20;
  if (usage_console_line >= limit) {
    const char *state = usage_failed          ? "ERROR"
                        : usage_writing       ? "ESCRIBIENDO"
                        : usage_dirty         ? "PENDIENTE"
                        : usage_runtime_dirty ? "RAM"
                                              : "OK";
    char text[64];
    const int count = snprintf(text, sizeof(text), "[CNT EEPROM] seq=%lu estado=%s\r\n",
                               (unsigned long)usage.sequence, state);
    if (count < 0 || count >= (int)sizeof(text)) {
      usage_console_line = 255;
      return;
    }
    const size_t len = (size_t)count;
    if (Serial.availableForWrite() < (int)len)
      return;
    Serial.write((const uint8_t *)text, len);
    usage_console_line = 255;
    return;
  }
  uint8_t m = usage_console_line / 10, b = usage_console_line % 10 / 5, k = usage_console_line % 5;
  if (usage_console_module < 2) {
    m = usage_console_module;
  }
  const char *label = k == 0   ? "Encendido"
                      : k == 1 ? "Reposo"
                      : k == 2 ? (m == 0 ? "Succion" : "Trabajo")
                      : k == 3 ? (m == 0 ? "Purga" : "Reservado")
                               : "Ciclos";
  if (m == 1 && k == 3) {
    ++usage_console_line;
    return;
  }
  char line[64];
  const char *module = m == 0 ? "MSE" : "FAE";
  const char *bank = b == 0 ? "TOTAL" : "PARCIAL";
  const uint32_t value = usage.bank[m][b].value[k];
  int len;
  if (k == 4)
    len = snprintf(line, sizeof(line), "[CNT %s %s] %s=%lu\r\n", module, bank, label,
                   (unsigned long)value);
  else
    len = snprintf(line, sizeof(line), "[CNT %s %s] %s=%lu:%02u:%02u\r\n", module, bank, label,
                   (unsigned long)(value / 3600UL), (unsigned)(value / 60UL % 60UL),
                   (unsigned)(value % 60UL));
  if (len < 0 || len >= (int)sizeof(line)) {
    usage_console_line = 20;
    return;
  }
  if (Serial.availableForWrite() < len)
    return;
  Serial.write((const uint8_t *)line, (size_t)len);
  ++usage_console_line;
}
