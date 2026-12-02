// Interfaz USB de ayuda, seguimiento y ensayo temporal. Depende del estado del sketch.
#pragma once

static const char *ui_help = nullptr;
static char ui_text[192];
static uint8_t ui_pos = 0, ui_len = 0;
static bool ui_watch = false, ui_stress = false, ui_stress_done = false;
static uint32_t ui_start = 0, ui_duration = 0, ui_end = 0, ui_last = 0;
static uint32_t ui_bcc_start = 0, ui_wd_start = 0, ui_mse_gaps = 0, ui_fae_gaps = 0;
static uint32_t ui_bcc_end = 0, ui_wd_end = 0;
static bool ui_completion_reported = true;
static bool ui_prev_mse = false, ui_prev_fae = false;
// Determina presencia de enlace por la antiguedad de la ultima trama del modulo.
static bool ui_live(uint32_t now, uint32_t last) {
  return g_link_up && (uint32_t)(now - last) < LINK_TIMEOUT_MS;
}
// Indica si queda una respuesta o texto de ayuda pendiente.
static bool ui_busy() {
  return ui_help || ui_len;
}
// Selecciona ayuda en flash; se transmite por partes desde ui_task().
static void ui_help_start(const char *topic) {
  if (!strcmp(topic, "") || !strcmp(topic, "all"))
    ui_help = PSTR("\r\n=== JBC MSE / FAE - CONSOLA USB ===\r\n"
                   "help estado   Estado y seguimiento\r\n"
                   "help vacio    Sensor A0 y calibracion\r\n"
                   "help fan      Ventilador PWM / RPM\r\n"
                   "help tiempos  Purga MSE y retraso FAE\r\n"
                   "help filtros  Filtros y simulacion de alarmas\r\n"
                   "help contadores  Totales, parciales y EEPROM\r\n"
                   "help test     Ensayo de estabilidad del bus\r\n"
                   "Mayusculas admitidas. Intro envia. 115200 baudios.\r\n"
                   "Los comandos anteriores siguen disponibles.\r\n");
  else if (!strcmp(topic, "estado"))
    ui_help = PSTR("\r\n[ESTADO]\r\nstatus / estado / ? : estado MSE, FAE y enlace\r\n"
                   "addr show : direcciones y confirmacion (mascaras 1=MSE, 2=FAE)\r\n"
                   "addr auto : rearmar descubrimiento; reiniciar estacion\r\n"
                   "scan : presencia de cada modulo\r\nalerts : alertas MSE, FAE, bus y BCC\r\n"
                   "watch on | off : resumen cada 2 s\r\n"
                   "Los errores BCC siguen saliendo con watch off.\r\n");
  else if (!strcmp(topic, "vacio"))
    ui_help = PSTR("\r\n[VACIO]\r\nvacdiag : ADC, mV, porcentaje, kPa y validez\r\n"
                   "Sensor -100..0kPa, alimentacion5V, OUT A0.\r\n"
                   "0kPa=4500mV; -100kPa=500mV nominales.\r\n"
                   "MSE > SENSOR DE VACIO: escala y calibracion EEPROM.\r\n"
                   "Sin medida valida: LCD0 y aviso sensor tras1s.\r\n"
                   "No cambia bomba, purga ni watchdog.\r\n");
  else if (!strcmp(topic, "fan"))
    ui_help = PSTR(
        "\r\n[VENTILADOR]\r\nfanstatus : PWM solicitado/aplicado, RPM y fallo\r\n"
        "fanpwm 10..100 : velocidad manual temporal\r\nfanpwm auto : volver al programa\r\n"
        "faeon : activar extraccion manual\r\nfaeoff : desactivar respetando retraso de trabajo\r\n"
        "fanpwm solo actua si FAE esta activo; no guarda en EEPROM.\r\n");
  else if (!strcmp(topic, "tiempos"))
    ui_help = PSTR("\r\n[TIEMPOS]\r\ndelay 0..300 : purga MSE, segundos (ej.: delay 1.5)\r\n"
                   "faedelay 0..300 : retraso de TRABAJO FAE, segundos enteros\r\n"
                   "FAE: solo trabajo en esta version.\r\n"
                   "Estos ajustes programan guardado diferido en EEPROM.\r\n");
  else if (!strcmp(topic, "filtros"))
    ui_help = PSTR(
        "\r\n[FILTROS / SIMULACION]\r\nclogmse 0..100 : alarma simulada MSE\r\n"
        "clogfae 0..100 : saturacion simulada FAE\r\ncritico | warn | clear : simulacion MSE\r\n"
        "alerts : consultar alarmas\r\nalerttest off : terminar demostracion LCD\r\n"
        "Desgaste estimado por horas; configuracion y mantenimiento en LCD.\r\n"
        "Las simulaciones de filtros pueden modificar datos persistentes.\r\n");
  else if (!strcmp(topic, "contadores"))
    ui_help = PSTR("\r\n[CONTADORES]\r\ncounters mse | fae | all : totales y parciales\r\n"
                   "counters save : solicitar checkpoint EEPROM\r\n"
                   "counters reset mse | fae : BORRAR parciales del modulo\r\n"
                   "Los totales se conservan. Confirmar resultado en [CNT EEPROM].\r\n"
                   "FAE: Encendido, Reposo, Trabajo y Ciclos.\r\n");
  else if (!strcmp(topic, "test"))
    ui_help =
        PSTR("\r\n[ENSAYO DE ESTABILIDAD]\r\nstress start [1..1440] : minutos (por defecto 10)\r\n"
             "stress status : resumen acumulado\r\nstress stop : terminar y mostrar resumen\r\n"
             "Observa trafico real: BCC, watchdog y caidas de enlace por modulo.\r\n"
             "No genera tramas ni activa bomba o ventilador.\r\n"
             "Fin de tiempo no implica exito; revisar incidencias y uso realizado.\r\n");
  else
    ui_help = PSTR("[CLI] Apartado desconocido. Escriba help.\r\n");
}
// Prepara el resumen del ensayo; usa los valores congelados si ya termino.
static void ui_stress_report(uint32_t now) {
  const uint32_t elapsed = (ui_stress ? now : ui_end) - ui_start;
  ui_len = (uint8_t)snprintf(
      ui_text, sizeof(ui_text), "[TEST %s] s=%lu BCC=%lu WD=%lu caidas MSE=%lu FAE=%lu\r\n",
      ui_stress ? "ACTIVO" : "FIN", (unsigned long)(elapsed / 1000UL),
      (unsigned long)((ui_stress ? console_bcc_total : ui_bcc_end) - ui_bcc_start),
      (unsigned long)((ui_stress ? console_watchdog_total : ui_wd_end) - ui_wd_start),
      (unsigned long)ui_mse_gaps, (unsigned long)ui_fae_gaps);
  ui_pos = 0;
}
// Interpreta ayuda/watch/stress. El ensayo observa trafico; no activa salidas.
static bool ui_command(const char *cmd) {
  if (!strcmp(cmd, "help") || !strcmp(cmd, "ayuda") || !strcmp(cmd, "menu")) {
    ui_help_start("");
    return true;
  }
  if (!strncmp(cmd, "help ", 5)) {
    ui_help_start(cmd + 5);
    return true;
  }
  if (!strcmp(cmd, "watch on")) {
    ui_watch = true;
    ui_last = millis() - 2000UL;
    return true;
  }
  if (!strcmp(cmd, "watch off")) {
    ui_watch = false;
    ui_help = PSTR("[CLI] Seguimiento detenido.\r\n");
    return true;
  }
  if (!strcmp(cmd, "stress start") || !strncmp(cmd, "stress start ", 13)) {
    if (ui_stress) {
      ui_help = PSTR("[TEST] Ya activo; use stress status o stress stop.\r\n");
      return true;
    }
    long minutes = 10;
    if (cmd[12]) {
      char *end;
      minutes = strtol(cmd + 13, &end, 10);
      if (end == cmd + 13 || *end || minutes < 1 || minutes > 1440) {
        ui_help = PSTR("[TEST] Use stress start [1..1440 minutos].\r\n");
        return true;
      }
    }
    ui_start = millis();
    ui_last = ui_start;
    ui_duration = (uint32_t)minutes * 60000UL;
    ui_bcc_start = console_bcc_total;
    ui_wd_start = console_watchdog_total;
    ui_prev_mse = ui_live(ui_start, g_mse_last_rx_ms);
    ui_prev_fae = ui_live(ui_start, g_fae_last_rx_ms);
    ui_mse_gaps = ui_prev_mse ? 0 : 1;
    ui_fae_gaps = ui_prev_fae ? 0 : 1;
    ui_stress = true;
    ui_stress_done = false;
    ui_completion_reported = false;
    ui_help = PSTR("[TEST] Iniciado. Modulos ya desconectados cuentan como una caida inicial.\r\n");
    return true;
  }
  if (!strcmp(cmd, "stress stop") || !strcmp(cmd, "stress status")) {
    if (!ui_stress && !ui_stress_done) {
      ui_help = PSTR("[TEST] Sin ensayo; use stress start.\r\n");
      return true;
    }
    if (!strcmp(cmd, "stress stop") && ui_stress) {
      ui_end = millis();
      ui_bcc_end = console_bcc_total;
      ui_wd_end = console_watchdog_total;
      ui_stress = false;
      ui_stress_done = true;
      ui_completion_reported = true;
    }
    ui_stress_report(millis());
    return true;
  }
  if (!strncmp(cmd, "stress", 6) || !strncmp(cmd, "watch", 5)) {
    ui_help = PSTR("[CLI] Use help test o help estado.\r\n");
    return true;
  }
  return false;
}
// Muestrea caidas y termina el ensayo; TX maximo de 16 bytes, cediendo prioridad al bus.
static void ui_task(bool blocked) {
  const uint32_t now = millis();
  const bool mse = ui_live(now, g_mse_last_rx_ms), fa = ui_live(now, g_fae_last_rx_ms);
  if (ui_stress) {
    if (ui_prev_mse && !mse)
      ++ui_mse_gaps;
    if (ui_prev_fae && !fa)
      ++ui_fae_gaps;
    ui_prev_mse = mse;
    ui_prev_fae = fa;
    if ((uint32_t)(now - ui_start) >= ui_duration) {
      ui_stress = false;
      ui_stress_done = true;
      ui_end = now;
      ui_bcc_end = console_bcc_total;
      ui_wd_end = console_watchdog_total;

      ui_last = now - 2000UL;
    }
  }
  if (!ui_busy()) {
    if (!ui_stress && ui_stress_done && !ui_completion_reported) {
      ui_stress_report(now);
      ui_completion_reported = true;
    } else if ((ui_watch || ui_stress) && (uint32_t)(now - ui_last) >= 2000UL) {
      ui_last = now;
      if (ui_stress)
        ui_stress_report(now);
      else {
        ui_len = (uint8_t)snprintf(
            ui_text, sizeof(ui_text), "[LIVE] MSE=%s FAE=%s FAN=%u%% RPM=%lu BCC=%lu WD=%lu\r\n",
            mse ? "OK" : "OFF", fa ? "OK" : "OFF", (unsigned)g_fan_applied_pct,
            (unsigned long)g_fan_rpm, (unsigned long)console_bcc_total,
            (unsigned long)console_watchdog_total);
        ui_pos = 0;
      }
    }
  }
  if (blocked || JbcUart.available())
    return;
  int room = Serial.availableForWrite();
  if (room > 16)
    room = 16;
  while (room-- > 0) {
    if (ui_len) {
      Serial.write((uint8_t)ui_text[ui_pos++]);
      if (ui_pos == ui_len) {
        ui_len = 0;
        ui_pos = 0;
      }
    } else if (ui_help) {
      const char c = (char)pgm_read_byte(ui_help++);
      if (!c) {
        ui_help = nullptr;
        break;
      }
      Serial.write((uint8_t)c);
    } else
      break;
  }
}
