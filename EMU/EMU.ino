// SPDX-License-Identifier: MIT OR GPL-2.0-only
/*
 * Proyecto experimental basado en el codigo original de IceCube20.
 * Autor original / Base: by IceCube20.
 * Adaptaciones del emulador: UpPic.
 * Se proporciona sin garantias; puede contener errores y no esta validado
 * para uso critico. El usuario debe verificar montaje y funcionamiento
 * antes de utilizarlo y asume los riesgos de su uso.
 * Se conservan las licencias y atribuciones del codigo original.
 *
 * EMU MSE + FAE - Mega 2560 - version limpia y comentada (17/11/2026).
 * Base: Prueba_Identidad_FAE. FAE solo trabajo, sin pulsadores de prueba.
 *
 * Conexion                  Pines / funcion
 * Consola USB               Serial, 115200 baudios.
 * Bus EMU                   Serial1, D18 TX / D19 RX, 250000 baudios, 8E1.
 * LCD Diablo16 / gen4-IB     Serial3, D14 TX / D15 RX; RESET D3 reservado (sin pulso al arrancar).
 * Bomba MSE                 D7 OC4B PWM, MOSFET 55NF06L, salida activa HIGH.
 * Sensor vacio              A0: OUT; alimentacion 5V y masa comun.
 * Ventilador FAE 4 hilos    D6 PWM 25 kHz (Timer4), D2/D21 tacometros.
 * Sin conexion externa     D4, D5/D20, D8 y D16/D17.
 *
 * Direcciones: par MSE/FAE dinamico (13/14 por defecto), confirmado por consultas.
 * Identificacion FAE conservada: 02:F2:8886792:0023330:F1_DIS_02.
 * Los nombres RELAY_* son historicos: el montaje utiliza MOSFET, no reles.
 *
 * P02: DLE STX | SRC DST FID CTRL LEN DATA | BCC | DLE ETX.
 * El TX duplica DLE en el payload y emite el BCC sin escapar.
 * Se conservan las dos semillas aceptadas por RX: su validez sigue bajo
 * investigacion. Esta limpieza no modifica parser, XOR ni temporizaciones.
 *
 * EEPROM: ajustes v12 en 0, identidad FAE en 64, filtros desde 128,
 * contadores desde 640. No cambiar estructuras, versiones ni offsets
 * sin una migracion: los datos guardados del usuario deben conservarse.
 *
 * Vacio: sensor analogico -100..0 kPa, 5V y 0.5..4.5V en A0.
 * LCD recibe lectura real filtrada; calibracion fisica pendiente.
 * BCC/LEN y watchdog de gatillo siguen pendientes de depuracion.
 */
#include <Arduino.h>
#include "JbcUartDiag.h"
#include "ConsoleEvents.h"
static ConsoleEvents console_events;
#include "TriggerTrace.h"
#include "VacuumConfig.h"
static TriggerTrace trigger_trace;
#include "SuctionPacketTrace.h"
static SuctionPacketTrace suction_packets;

// Revision del emulador: independiente de las identidades del protocolo JBC.
#define EMULATOR_VERSION "R024"
#include "FirmwareInfo.h"
#include <string.h>
#include <stddef.h>
#include <EEPROM.h>
#include <avr/eeprom.h>
#include <util/atomic.h>
#include <avr/pgmspace.h>

// RES del LCD reservado en D3: INPUT sin pull-up; no se fuerza reset al arrancar.
#define RESET_DIABLO 3


#define DBG_SHOW_RX 0
#define DBG_SHOW_TX 0
#define DBG_SHOW_PROTO 0
#define DBG_SHOW_ERR 1

uint32_t g_mse_last_rx_ms = 0;
uint32_t g_fae_last_rx_ms = 0;
#define LINK_TIMEOUT_MS 1500UL

// ============================================================================
// PROTOCOLO JBC: delimitadores, direcciones y comandos.
// ============================================================================
static const uint8_t DLE = 0x10;
static const uint8_t STX = 0x02;
static const uint8_t ETX = 0x03;
static const uint8_t SOH = 0x01;

static const uint8_t ADDR_MASTER = 0x00;
static uint8_t ADDR_MSE = 0x13; // Direccion runtime, independiente de la identidad MS.
#include "JbcAddresses.h"
static JbcAddresses jbc_addresses;
#define FAE_ADDR_DEFAULT 0x14

static const uint8_t FID_HS = 0xFD;

static const uint8_t M_HS = 0x00;
static const uint8_t M_ACK = 0x06;
static const uint8_t M_NACK = 0x15;
static const uint8_t M_SYN = 0x16;
static const uint8_t M_RESET = 0x20;

static const uint8_t CTRL_SYN_P02 = 0x16;
static const uint8_t M_R_DEVICEID = 0x1E;
static const uint8_t M_W_DEVICEID = 0x1F;
static const uint8_t M_FIRMWARE = 0x21;

static const uint8_t CTRL_TELEMETRY = 0xB0;
static const uint8_t CTRL_TRIGGER = 0xB1;
static const uint8_t CTRL_MAINT = 0xFE;

// Tipo de actuador local; NO cambia identidad ni protocolo JBC.
enum SuctionMode : uint8_t { SUCTION_MSE=0, SUCTION_MVE=1 };
static uint8_t g_suction_mode=SUCTION_MSE;
// Identidad fijada al cargar EEPROM durante setup. No cambiar en una sesion JBC.
static uint8_t g_suction_identity_mode=SUCTION_MSE;
static uint32_t g_mse_purge_ms = 300UL;

#define FE_M_R_SUCTIONLEVEL 48      // 0x30
#define FE_M_W_SUCTIONLEVEL 49      // 0x31
#define FE_M_R_FLOW 50              // 0x32
#define FE_M_R_SPEED 51             // 0x33
#define FE_M_R_SELECTFLOW 52        // 0x34
#define FE_M_W_SELECTFLOW 53        // 0x35
#define FE_M_R_STANDINTAKES 54      // 0x36
#define FE_M_R_INTAKEACTIVATION 56  // 0x38
#define FE_M_W_INTAKEACTIVATION 57  // 0x39
#define FE_M_R_SUCTIONDELAY 58      // 0x3A
#define FE_M_W_SUCTIONDELAY 59      // 0x3B
#define FE_M_R_DELAYTIME 60         // 0x3C
#define FE_M_R_ACTIVATIONPEDAL 61   // 0x3D
#define FE_M_R_PEDALMODE 63         // 0x3F
#define FE_M_R_FILTERSTATUS 65      // 0x41
#define FE_M_R_RESETFILTER 66       // 0x42
#define FE_M_R_CONNECTEDPEDAL 68    // 0x44
#define FE_M_R_FILTERSAT 69         // 0x45
#define FE_M_R_STATERROR 89         // 0x59
#define FE_M_R_CONTINUOUSSUCTION 87 // 0x57
#define FE_M_W_CONTINUOUSSUCTION 88 // 0x58
#define MOD_NONE 0
#define MOD_MSE 1
#define MOD_FAE 2

#pragma pack(push, 1)
// Formato persistente de filtros: empaquetado y CRC. Conservar campos y orden.
struct FilterRecord {
  uint8_t magic0, magic1, version, flags;
  uint32_t sequence, carbonSeconds, filterSeconds;
  uint16_t carbonBaseLife, filterBaseSat, carbonHours, filterHours, crc;
};
#pragma pack(pop)

#pragma pack(push, 1)
// Ajustes v9: conserva v8 y agrega la direccion MSE del par confirmado.
struct PersistCfg {
  uint8_t magic0, magic1, version, simAlarm;
  uint32_t msePurgeMs;
  uint16_t delaySecWorkFae;
  uint16_t reservedFae;
  uint8_t faeAddr, faeAddrLocked;
  uint8_t faeSuctionLevel;
  uint16_t faeSelectFlow;
  uint16_t mseTriggerTimeoutMs;
  uint16_t fan2Scale;
  uint8_t fanCount;
  uint8_t mseAddr;
  VacuumCalibration vacuum;
  uint8_t suctionMode;
  uint8_t pumpPower; // v12: PWM MSE 50..100%, default 100
  uint8_t checksum;
};
#pragma pack(pop)
static_assert(sizeof(PersistCfg) < 64, "EEPROM config overlaps FAE ID");
struct PersistCfgV11;
struct PersistCfgV10;
struct PersistCfgV9;
struct PersistCfgV8;
struct PersistCfgV7;
struct PersistCfgV4; // Visible tambien para los prototipos generados por Arduino.

// ============================================================================
// IDENTIDADES: cadenas publicadas al consultar firmware/device ID.
// ============================================================================
static const char MSE_FW_STR[] PROGMEM = "02:MS:CAP_02:8886610:0051111";
static const char MSE_DEVID_STR[] PROGMEM = "00330619700101001552MS02";
// CANDIDATO EXPERIMENTAL: familia MV inferida del modelo MVE. No es captura OEM.
// Se conserva el resto de la plantilla del emulador MS; validar con la DME.
static const char MVE_FW_STR[] PROGMEM = "02:MV:CAP_02:8886610:0051111";
static const char MVE_DEVID_STR[] PROGMEM = "00330619700101001552MV02";
#define MVE_FW_LEN (sizeof(MVE_FW_STR)-1)
#define MVE_DEVID_LEN (sizeof(MVE_DEVID_STR)-1)
static_assert(sizeof(MSE_FW_STR)==sizeof(MVE_FW_STR),"identity firmware length");
static_assert(sizeof(MSE_DEVID_STR)==sizeof(MVE_DEVID_STR),"identity device length");
#define MSE_FW_LEN (sizeof(MSE_FW_STR) - 1)
#define MSE_DEVID_LEN (sizeof(MSE_DEVID_STR) - 1)

// Identificacion de la prueba de compatibilidad; 31 bytes, sin cambiar identidad MSE.
static const char FAE_FW_STR[] PROGMEM = "02:F2:8886792:0023330:F1_DIS_02";
#define FAE_FW_LEN (sizeof(FAE_FW_STR) - 1)
#define FAE_DEVID_LEN 32

// ============================================================================
// ESTADO DE MODULOS, PROGRAMAS Y AVISOS.
// ============================================================================
uint8_t g_vacuum_level = 0;
bool g_suction_on = false;
bool g_clogged = false;
bool g_filter_sat = false;
bool g_leakage = false;

#define ST_BIT_SUCTION_ON 0
#define ST_BIT_CLOGGED 1
#define ST_BIT_FILTER_SAT 2
#define ST_BIT_LEAKAGE 3

#define ALM_VAC_FILTER_SAT 78
#define ALM_ERR_FILTER_SAT 8
#define ALM_VAC_CLOGGED 92
#define ALM_ERR_CLOGGED 4

#define WORK_IDX 0
struct {
  float delaySec[1];

} st = {{0.5f}};

// Solo trabajo: no hay controlador, retardo ni salida de soporte en esta version.
struct FaeState {
  uint8_t addr;
  bool addr_locked;
  uint8_t dev_id[FAE_DEVID_LEN];
  uint8_t suctionLevel;
  uint16_t selectFlow;
  uint16_t flow_x1000;
  uint16_t speed_rpm;
  uint8_t intakeWork;
  uint16_t delaySecWork;
  uint16_t filterLife;
  uint16_t filterSat;
  uint16_t statError;
  uint8_t continuous;
  uint8_t pedalAct;
  uint8_t pedalMode;
} fae;
#include "FaeIntake.h"
static FaeIntake fae_work;
static void fae_task();
// Aplica una orden de trabajo y recalcula inmediatamente su salida y retardo.
static void fae_work_set(bool active) {
  fae.intakeWork = active;
  fae_work.set(active, millis(), fae.delaySecWork);
  fae_task();
}

static const uint8_t FAE_PROG_LOW = 0;
static const uint8_t FAE_PROG_MEDIUM = 1;
static const uint8_t FAE_PROG_HIGH = 2;
static const uint8_t FAE_PROG_CUSTOM = 3;

static const uint8_t FAE_PRESET_LOW_PCT = 30;
static const uint8_t FAE_PRESET_MEDIUM_PCT = 60;
static const uint8_t FAE_PRESET_HIGH_PCT = 100;

static const uint16_t ALERT_MSE_FILTER_WARN = 0x01;
static const uint16_t ALERT_MSE_FILTER_BLOCK = 0x02;
static const uint16_t ALERT_MSE_LEAK = 0x04;
static const uint16_t ALERT_MSE_SENSOR = 0x08;
static const uint16_t ALERT_MSE_TRIGGER = 0x10;
static const uint16_t ALERT_FAE_CARBON_WARN = 0x01;
static const uint16_t ALERT_FAE_CARBON_EMPTY = 0x02;
static const uint16_t ALERT_FAE_FILTER_WARN = 0x04;
static const uint16_t ALERT_FAE_FILTER_HIGH = 0x08;
static const uint16_t ALERT_FAE_OTHER = 0x10;
static const uint16_t ALERT_CARBON_WARN_X10 = 200;
static const uint16_t ALERT_SAT_WARN_X10 = 750;
static const uint16_t ALERT_SAT_HIGH_X10 = 900;
static const uint32_t ALERT_SENSOR_DELAY_MS = 1000;
static const uint32_t ALERT_LEAK_DELAY_MS = 1500;
static const uint32_t ALERT_EVENT_HOLD_MS = 5000;

// Construye avisos de vida de carbon y saturacion a partir de sus umbrales.
static uint16_t alerts_fae_bits(uint8_t initialized, uint16_t carbon, uint16_t saturation,
                                uint16_t nativeError) {
  uint16_t bits = 0;
  if (initialized & 1) {
    if (carbon == 0)
      bits |= ALERT_FAE_CARBON_EMPTY;
    else if (carbon <= ALERT_CARBON_WARN_X10)
      bits |= ALERT_FAE_CARBON_WARN;
  }
  if (initialized & 2) {
    if (saturation >= ALERT_SAT_HIGH_X10)
      bits |= ALERT_FAE_FILTER_HIGH;
    else if (saturation >= ALERT_SAT_WARN_X10)
      bits |= ALERT_FAE_FILTER_WARN;
  }
  if (nativeError & (uint16_t)~0x000C)
    bits |= ALERT_FAE_OTHER;
  return bits;
}
// Confirma una condicion solo si se mantiene durante el tiempo indicado.
static bool alerts_delayed(bool condition, uint32_t now, uint32_t delayMs, bool &tracking,
                           uint32_t &since) {
  if (!condition) {
    tracking = false;
    return false;
  }
  if (!tracking) {
    tracking = true;
    since = now;
  }
  return (uint32_t)(now - since) >= delayMs;
}
// Comprueba una fecha limite con resta firmada, tolerando rollover de millis().
static bool alerts_deadline_active(uint32_t now, uint32_t until) {
  return until != 0 && (int32_t)(until - now) > 0;
}

static uint32_t alert_bcc_mse_until = 0, alert_bcc_fae_until = 0, alert_trigger_until = 0;

// Atribuye el destino corrupto a MSE, FAE o modulo no identificado.
static uint8_t bcc_module(uint8_t dst) {
  if (dst == ADDR_MSE)
    return 1;
  if (dst == fae.addr)
    return 2;
  return 0;
}
// Activa el aviso BCC solo en el modulo atribuible; el resumen queda en consola.
static void bcc_alert_route(uint8_t dst) {
  const uint8_t module = bcc_module(dst);
  if (module == 1)
    alert_bcc_mse_until = millis() + ALERT_EVENT_HOLD_MS;
  else if (module == 2)
    alert_bcc_fae_until = millis() + ALERT_EVENT_HOLD_MS;
}
static uint16_t alert_bcc_count = 0;
static uint32_t console_bcc_total = 0, console_watchdog_total = 0;
static uint16_t lcd_mse_alerts = 0, lcd_fae_alerts = 0;
static uint8_t lcd_bus_alerts = 0;
static uint16_t alert_demo_mse = 0, alert_demo_fae = 0;
static uint8_t alert_demo_bus = 0;
static uint32_t alert_demo_until = 0;

// Traduce el programa local a la tabla de codigos JBC verificada en el proyecto.
static uint8_t fae_program_to_bus(uint8_t local) {
  if (local == FAE_PROG_LOW)
    return 2;
  if (local == FAE_PROG_HIGH)
    return 0;
  return local;
}
// Traduccion inversa de programa; no modifica la consigna de caudal.
static uint8_t fae_program_from_bus(uint8_t raw) {
  if (raw == 2)
    return FAE_PROG_LOW;
  if (raw == 0)
    return FAE_PROG_HIGH;
  return raw;
}

// Limita la consigna personalizada al rango de decimas de porcentaje admitido.
static uint16_t fae_custom_flow_clamp(uint16_t flow) {
  if (flow < 100)
    return 100;
  return flow > 1000 ? 1000 : flow;
}
// Obtiene el porcentaje de consigna segun programa; no es una medicion de flujo.
static uint8_t fae_setpoint_percent() {
  switch (fae.suctionLevel) {
  case FAE_PROG_LOW:
    return FAE_PRESET_LOW_PCT;
  case FAE_PROG_MEDIUM:
    return FAE_PRESET_MEDIUM_PCT;
  case FAE_PROG_HIGH:
    return FAE_PRESET_HIGH_PCT;
  case FAE_PROG_CUSTOM:
    return (uint8_t)((fae_custom_flow_clamp(fae.selectFlow) + 5) / 10);
  default:
    return 0;
  }
}

// Salidas historicamente llamadas RELAY: D7 acciona Q3; D8 no se conecta al montaje.
// ============================================================================
// ACTUADORES Y PWM: bomba MSE y un unico extractor FAE.
// ============================================================================
#define RELAY_PIN 7
#define RELAY_ACTIVE_LOW 0

#define RELAY2_PIN 8
#define RELAY2_ACTIVE_LOW 0

uint32_t g_relay_off_deadline = 0;
uint32_t g_fae_relay_off_deadline = 0;

static void counters_sync();

// Escribe el nivel electrico segun polaridad; nombre heredado para salidas MOSFET.
static inline void relay_hw_write(uint8_t pin, uint8_t active_low, bool on) {
  digitalWrite(pin, (active_low ? !on : on) ? HIGH : LOW);
}

// Estado logico separado del nivel instantaneo de OC4B.
#include "LocalControl.h"
static LocalControl local_control;
#include "ModuleReconnect.h"
static ModuleReconnect module_reconnect;
static bool g_pump_requested=false;
static bool g_pump_on=false;
static uint8_t g_pump_power=100,g_pump_applied=255;
static uint32_t g_pump_started=0;
static void pump_pwm_write(uint8_t percent);
static void pump_task();
static void relay_set(bool on) {
  if(module_reconnect.blocksOutput())on=false;
  g_pump_requested=on;
  on=on || (local_control.mask&1);
  if(module_reconnect.blocksOutput())on=false;
  if(g_pump_on==on)return;
  g_pump_on=on;
  if(on)g_pump_started=millis();
  pump_task();
  counters_sync();
}

#if !defined(__AVR_ATmega2560__) || F_CPU != 16000000UL
#error "Este controlador requiere Mega2560 a 16 MHz y Timer4 libre"
#endif
static const uint8_t FAN_PWM_PIN = 6, FAN_TACH_PIN = 2;
static const uint16_t FAN_PWM_HZ = 25000;
static uint16_t g_fan_pwm_hz = FAN_PWM_HZ;
static uint16_t g_fan_pwm_top = (F_CPU / FAN_PWM_HZ) - 1;
static const uint8_t FAN_TACH_PULSES_PER_REV = 2;
static const uint8_t FAN_MIN_RUNNING_PERCENT = 20;
static const uint16_t FAN_START_BOOST_MS = 500;
static const uint16_t FAN_RPM_SAMPLE_MS = 1000;
static const uint16_t FAN_RPM_GRAPH_MAX = 6000;
static uint16_t g_fan_rpm_scale = FAN_RPM_GRAPH_MAX;
static const uint8_t FAN2_TACH_PIN=21;
static uint8_t g_fan_count=1;
static uint16_t g_fan2_scale=6000,g_fan2_rpm=0;
static volatile uint32_t g_fan2_pulses=0,g_fan2_last_edge_us=0;
static volatile bool g_fan2_seen=false;
static bool g_fan2_fault=false;
static uint32_t g_fan2_started_ms=0;
static const uint16_t FAN_RPM_REPORT_LIMIT = 30000;
static const uint32_t FAN_TACH_MIN_EDGE_US = 100;
static const uint32_t FAN_TACH_TIMEOUT_US = 2000000UL;
static const uint32_t FAN_TACH_START_GRACE_MS = 3000;
static const bool FAN_TACH_REQUIRED = true;
static_assert(FAN_TACH_PULSES_PER_REV > 0, "Pulsos/vuelta no puede ser cero");
static_assert(FAN_RPM_GRAPH_MAX >= 100 && FAN_RPM_GRAPH_MAX <= 30000 &&
                  FAN_RPM_GRAPH_MAX % 100 == 0,
              "Escala RPM: 100..30000, multiplo de 100");
static_assert(FAN_MIN_RUNNING_PERCENT <= 100, "PWM minimo invalido");
static_assert(F_CPU == 16000000UL, "Timer4 requiere Mega a16MHz");

static bool g_fan_enabled = false, g_fan_boost = false, g_fan_tach_fault = false;
static uint8_t g_fan_requested_pct = 0, g_fan_applied_pct = 0, g_fan_pwm_last = 255;
static uint8_t g_fan_override_pct = 0;
static uint16_t g_fan_rpm = 0;
static uint32_t g_fan_started_ms = 0, g_fan_sample_ms = 0;
static volatile uint32_t g_fan_pulses = 0, g_fan_last_edge_us = 0;
static volatile bool g_fan_tach_seen = false;

// ISR corta de tacometro: cuenta flancos y rechaza pulsos demasiado proximos.
static void fan_tach_isr() {
  const uint32_t now = micros();
  if (g_fan_tach_seen && (uint32_t)(now - g_fan_last_edge_us) < FAN_TACH_MIN_EDGE_US)
    return;
  g_fan_last_edge_us = now;
  g_fan_tach_seen = true;
  ++g_fan_pulses;
}
// Segundo tacometro independiente, mismo filtro de flancos que el primero.
static void fan2_tach_isr() {
  const uint32_t now=micros();
  if(g_fan2_seen && (uint32_t)(now-g_fan2_last_edge_us)<FAN_TACH_MIN_EDGE_US)return;
  g_fan2_last_edge_us=now;g_fan2_seen=true;++g_fan2_pulses;
}
static void fan_count_apply(uint8_t count) {
  if(count!=g_fan_count)g_fan2_started_ms=millis();
  g_fan_count=count;
  if(count==1)g_fan2_fault=false;
}
// Compensa la inversion de Q1. En 0/100% usa nivel fijo; resto con OC4A invertida.
static void fan_pwm_write(uint8_t percent) {
  if (percent > 100)
    percent = 100;
  if (g_fan_pwm_last == percent)
    return;
  g_fan_pwm_last = percent;
  g_fan_applied_pct = percent;
  const uint8_t compareMask = _BV(COM4A1) | _BV(COM4A0);
  if (percent == 0 || percent == 100) {

    TCCR4A &= (uint8_t)~compareMask;
    digitalWrite(FAN_PWM_PIN, percent == 0 ? HIGH : LOW);
  } else {
    const uint16_t compare = (uint16_t)((uint32_t)(g_fan_pwm_top + 1) * percent / 100);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      OCR4A = compare;
      TCCR4A = (uint8_t)((TCCR4A & (uint8_t)~compareMask) | compareMask);
    }
  }
}
// OC4B D7 no invertida: 0=apagada, 100=nivel alto fijo.
// Comparte TOP/frecuencia con OC4A D6, nunca sus bits de comparacion.
static void pump_pwm_write(uint8_t percent) {
  if(g_pump_applied==percent)return;
  g_pump_applied=percent;
  const uint8_t mask=_BV(COM4B1)|_BV(COM4B0);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR4A &= (uint8_t)~mask;
    if(percent==0 || percent==100)digitalWrite(RELAY_PIN,percent?HIGH:LOW);
    else {
      OCR4B=(uint16_t)((uint32_t)(g_fan_pwm_top+1)*percent/100);
      TCCR4A|=_BV(COM4B1);
    }
  }
}
static void pump_task() {
  uint8_t power=0;
  if(g_pump_on) {
    power=100;
    if(g_suction_mode==SUCTION_MSE && (uint32_t)(millis()-g_pump_started)>=250UL)
      power=g_pump_power;
  }
  pump_pwm_write(power);
}
// Reserva Timer4 para 25 kHz, manda parada PWM y configura la interrupcion de D2.
static void fan_init() {
  digitalWrite(FAN_PWM_PIN, HIGH);
  pinMode(FAN_PWM_PIN, OUTPUT);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR4B = 0;
    TCCR4A = _BV(WGM41);
    TCCR4C = 0;
    TIMSK4 = 0;
    TCNT4 = 0;
    ICR4 = g_fan_pwm_top;
    OCR4A = 0;
    TCCR4B = _BV(WGM43) | _BV(WGM42) | _BV(CS40);
    g_fan_pulses = 0;
    g_fan_last_edge_us = 0;
    g_fan_tach_seen = false;
  }
  g_fan_enabled = false;
  g_fan_boost = false;
  g_fan_tach_fault = false;
  g_fan_requested_pct = 0;
  g_fan_rpm = 0;
  g_fan_pwm_last = 255;
  fan_pwm_write(0);
  pinMode(FAN_TACH_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FAN_TACH_PIN), fan_tach_isr, FALLING);
  pinMode(FAN2_TACH_PIN,INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(FAN2_TACH_PIN),fan2_tach_isr,FALLING);
  g_fan_sample_ms = millis();
}
// Reprogramar Timer4 detenido evita un TOP menor que el contador en marcha.
static void fan_frequency_apply(uint16_t hz) {
  if(hz==g_fan_pwm_hz)return;
  const uint8_t percent=g_fan_applied_pct;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR4B=0;TCNT4=0;
    g_fan_pwm_hz=hz;g_fan_pwm_top=(F_CPU/hz)-1;
    ICR4=g_fan_pwm_top;
    g_fan_pwm_last=255;fan_pwm_write(percent);
    g_pump_applied=255;pump_task();
    TCCR4B=_BV(WGM43)|_BV(WGM42)|_BV(CS40);
  }
}
// Gestiona habilitacion, arranque reforzado e historial de RPM; no corta los 12 V.
static void fan_set_enabled(bool enabled) {
  if (g_fan_enabled == enabled)
    return;
  g_fan_enabled = enabled;
  counters_sync();
  if (enabled) {
    g_fan_started_ms = millis();
    g_fan2_started_ms=g_fan_started_ms;
    // Muestreo continuo: no borrar RPM, ventana ni pulsos al activar.
    // Algunos ventiladores mantienen giro real con PWM al 0%.
    g_fan_boost = true;
    g_fan_tach_fault = false;
  } else {
    g_fan_requested_pct = 0;
    g_fan2_fault=false;
    g_fan_boost = false;
    g_fan_tach_fault = false;
    fan_pwm_write(0);
  }
}
// Actualiza PWM, refuerzo de arranque, muestreo de RPM y aviso por ausencia de pulsos.
static void fan_task() {
  const uint32_t now = millis();
  g_fan_requested_pct =
      g_fan_enabled ? (g_fan_override_pct ? g_fan_override_pct : fae_setpoint_percent()) : 0;
  g_fan_boost = g_fan_enabled && (uint32_t)(now - g_fan_started_ms) < FAN_START_BOOST_MS;
  uint8_t target = g_fan_requested_pct;
  if (g_fan_enabled && target < FAN_MIN_RUNNING_PERCENT)
    target = FAN_MIN_RUNNING_PERCENT;
  if (g_fan_boost)
    target = 100;
  fan_pwm_write(target);

  const uint32_t elapsed = now - g_fan_sample_ms;
  if (elapsed >= FAN_RPM_SAMPLE_MS) {
    uint32_t pulses = 0,pulses2=0;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      pulses = g_fan_pulses;
      g_fan_pulses = 0;
      pulses2=g_fan2_pulses;g_fan2_pulses=0;
    }
    const uint64_t rpm =
        (uint64_t)pulses * 60000ULL / ((uint64_t)elapsed * FAN_TACH_PULSES_PER_REV);
    g_fan_rpm = (uint16_t)(rpm > FAN_RPM_REPORT_LIMIT ? FAN_RPM_REPORT_LIMIT : rpm);
    const uint64_t rpm2=(uint64_t)pulses2*60000ULL/((uint64_t)elapsed*FAN_TACH_PULSES_PER_REV);
    g_fan2_rpm=(uint16_t)(rpm2>FAN_RPM_REPORT_LIMIT?FAN_RPM_REPORT_LIMIT:rpm2);
    g_fan_sample_ms = now;
  }
  bool seen = false;
  uint32_t lastEdge = 0;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    seen = g_fan_tach_seen;
    lastEdge = g_fan_last_edge_us;
  }
  g_fan_tach_fault = FAN_TACH_REQUIRED && g_fan_enabled &&
                     (uint32_t)(now - g_fan_started_ms) >= FAN_TACH_START_GRACE_MS &&
                     (!seen || (uint32_t)(micros() - lastEdge) >= FAN_TACH_TIMEOUT_US);
  bool seen2;uint32_t edge2;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE){seen2=g_fan2_seen;edge2=g_fan2_last_edge_us;}
  g_fan2_fault=FAN_TACH_REQUIRED && g_fan_count==2 && g_fan_enabled &&
    (uint32_t)(now-g_fan2_started_ms)>=FAN_TACH_START_GRACE_MS &&
    (!seen2 || (uint32_t)(micros()-edge2)>=FAN_TACH_TIMEOUT_US);
  fae.speed_rpm = g_fan_rpm;
}
// Alterna AA5F canal1/2 cada250ms (cada canal500ms); envio completo y acotado.
static void fan_lcd_task() {
  static uint32_t last = 0;
  static uint8_t seq = 0;
  const uint32_t now = millis();
  if ((uint32_t)(now - last) < 250UL || Serial3.availableForWrite() < 16)
    return;
  static uint8_t channel=0;
  channel^=1;
  uint8_t p[16] = {0xAA, 0x5F, 1};
  const bool second=channel!=0;
  const uint16_t measured=second?g_fan2_rpm:g_fan_rpm;
  const uint16_t scale=second?g_fan2_scale:g_fan_rpm_scale;
  p[2]=second?2:1;
  p[3] = seq++;
  p[4] = (uint8_t)measured;
  p[5] = (uint8_t)(measured >> 8);
  p[6] = g_fan_requested_pct;
  p[7] = g_fan_applied_pct;
  p[8] = (g_fan_enabled ? 1 : 0) | (g_fan_boost ? 2 : 0) | ((second?g_fan2_seen:g_fan_tach_seen) ? 4 : 0) |
         ((second?g_fan2_fault:g_fan_tach_fault) ? 8 : 0) | (g_fan_override_pct ? 16 : 0);
  p[9] = FAN_TACH_PULSES_PER_REV;
  p[10] = (uint8_t)(scale & 0xFF);
  p[11] = (uint8_t)(scale >> 8);
  p[12] = (uint8_t)(g_fan_pwm_hz & 0xFF);
  p[13] = (uint8_t)(g_fan_pwm_hz >> 8);
  p[14]=g_fan_count;
  for (uint8_t i = 0; i < 15; ++i)
    p[15] ^= p[i];
  Serial3.write(p, sizeof(p));
  last = now;
}
// Muestra estado, consigna, PWM aplicado, RPM y diagnostico del ventilador.
static void fan_print_status() {
  Serial.print(F("[FAN] enable="));
  Serial.print(g_fan_enabled);
  Serial.print(F(" req="));
  Serial.print(g_fan_requested_pct);
  Serial.print(F(" applied="));
  Serial.print(g_fan_applied_pct);
  Serial.print(F(" boost="));
  Serial.print(g_fan_boost);
  Serial.print(F(" RPM="));
  Serial.print(g_fan_rpm);
  Serial.print(F(" tachFault="));
  Serial.print(g_fan_tach_fault);
  Serial.print(F(" override="));
  Serial.println(g_fan_override_pct);
}
// Valida una consigna temporal de consola; auto devuelve el control al programa.
static void fan_pwm_command(const char *text) {
  if (!strcmp(text, "auto")) {
    g_fan_override_pct = 0;
    Serial.println(F("[FAN] programa automatico"));
    return;
  }
  char *end;
  const long value = strtol(text, &end, 10);
  if (end == text || *end != '\0' || value < 10 || value > 100) {
    Serial.println(F("fanpwm 10..100|auto; solo cambia velocidad si FAE esta activo"));
    return;
  }
  g_fan_override_pct = (uint8_t)value;
  Serial.println(F("[FAN] PWM de prueba, sin guardar EEPROM; fanpwm auto para volver"));
}

// Habilitacion logica FAE: controla el PWM D6; D8 se conserva sin conexion externa.
static void relay2_set(bool on) {
  if (g_fan_enabled == on)
    return;
  fan_set_enabled(on);
  relay_hw_write(RELAY2_PIN, RELAY2_ACTIVE_LOW, on);
}

static void schedule_cfg_save();
// ============================================================================
// FILTROS: estimacion por horas y journal EEPROM independiente.
// ============================================================================
static const uint16_t FILTER_EEPROM_BASE = 128;
static const uint8_t FILTER_SLOTS = 16, FILTER_STRIDE = 32;

static_assert(sizeof(FilterRecord) <= FILTER_STRIDE, "Filter slot too small");
static FilterRecord filter_state, filter_snapshot;
static uint8_t filter_slot = FILTER_SLOTS - 1, filter_write_slot, filter_write_step;
static bool filter_writing = false, filter_dirty = false, filter_write_failed = false;
static uint32_t filter_revision = 1, filter_saved_revision = 0, filter_snapshot_revision;
static uint32_t filter_last_ms, filter_fraction_ms, filter_checkpoint_ms;
static uint32_t filter_save_after_ms;
static bool filter_previous_on = false;
static bool filter_runtime_dirty = false;

// Calcula el CRC del registro de filtros excluyendo sus dos bytes de CRC.
static uint16_t filter_crc(const FilterRecord &value) {
  const uint8_t *p = (const uint8_t *)&value;
  uint16_t crc = 0xFFFF;
  for (uint8_t i = 0; i < sizeof(value) - 2; ++i) {
    crc ^= (uint16_t)p[i] << 8;
    for (uint8_t b = 0; b < 8; ++b)
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
  }
  return crc;
}
// Descarta registros incompletos, de otra version o con CRC incorrecto.
static bool filter_record_valid(const FilterRecord &r) {
  return r.magic0 == 'F' && r.magic1 == 'L' && r.version == 1 && (r.flags & ~3) == 0 &&
         r.carbonBaseLife <= 1000 && r.filterBaseSat <= 1000 && r.carbonHours <= 30000 &&
         r.filterHours <= 30000 && r.crc == filter_crc(r);
}
// Estima vida de carbon y saturacion por horas; no mide obstruccion fisica.
static void fae_filters_recalculate() {
  uint32_t used = 0;
  if (filter_state.carbonHours)
    used = (uint64_t)filter_state.carbonSeconds * 1000ULL /
           ((uint32_t)filter_state.carbonHours * 3600UL);
  fae.filterLife =
      (filter_state.flags & 1)
          ? (used >= filter_state.carbonBaseLife ? 0 : filter_state.carbonBaseLife - used)
          : 0;
  used = 0;
  if (filter_state.filterHours)
    used = (uint64_t)filter_state.filterSeconds * 1000ULL /
           ((uint32_t)filter_state.filterHours * 3600UL);
  const uint32_t saturation = filter_state.filterBaseSat + used;
  fae.filterSat = (filter_state.flags & 2) ? (saturation > 1000 ? 1000 : saturation) : 0;

  fae.statError &= (uint16_t)~0x000C;
  if ((filter_state.flags & 2) && fae.filterSat >= 900)
    fae.statError |= 0x0004;
  else if ((filter_state.flags & 2) && fae.filterSat >= 750)
    fae.statError |= 0x0008;
}
// Publica validez de las dos estimaciones segun configuracion del registro.
static uint8_t fae_filter_flags() {
  return filter_state.flags | (filter_state.carbonHours ? 4 : 0) |
         (filter_state.filterHours ? 8 : 0);
}
// Marca revision pendiente y difiere su persistencia para agrupar cambios.
static void fae_filter_changed() {
  ++filter_revision;
  filter_dirty = true;
  filter_write_failed = false;
  filter_save_after_ms = millis() + 1500UL;
  schedule_cfg_save();
}
// Restablece solo el historial de carbon; conserva el del filtro.
static void fae_filter_reset_carbon() {
  filter_state.carbonSeconds = 0;
  filter_state.carbonBaseLife = 1000;
  filter_state.flags |= 1;
  fae_filters_recalculate();
  fae_filter_changed();
}
// Restablece solo el historial del filtro; conserva el del carbon.
static void fae_filter_replace_filter() {
  filter_state.filterSeconds = 0;
  filter_state.filterBaseSat = 0;
  filter_state.flags |= 2;
  fae_filters_recalculate();
  fae_filter_changed();
}
// Actualiza las vidas nominales configuradas sin cambiar el formato EEPROM.
static void fae_filter_set_hours(uint16_t carbon, uint16_t filter) {
  if (filter_state.carbonHours == carbon && filter_state.filterHours == filter)
    return;
  filter_state.carbonHours = carbon;
  filter_state.filterHours = filter;
  fae_filters_recalculate();
  fae_filter_changed();
}
// Simula saturacion FAE para pruebas; no cambia la vida del carbon.
static void fae_filter_simulate_saturation(uint16_t pct) {
  filter_state.filterBaseSat = pct > 100 ? 1000 : pct * 10;
  filter_state.filterSeconds = 0;
  filter_state.flags |= 2;
  fae_filters_recalculate();
  fae_filter_changed();
}
// Recupera el registro valido mas reciente del journal de filtros.
static void fae_filters_load() {
  bool found = false;
  for (uint8_t slot = 0; slot < FILTER_SLOTS; ++slot) {
    FilterRecord candidate;
    EEPROM.get(FILTER_EEPROM_BASE + (uint16_t)slot * FILTER_STRIDE, candidate);
    if (filter_record_valid(candidate) &&
        (!found || (int32_t)(candidate.sequence - filter_state.sequence) > 0)) {
      filter_state = candidate;
      filter_slot = slot;
      found = true;
    }
  }
  if (!found) {
    memset(&filter_state, 0, sizeof(filter_state));
    filter_state.magic0 = 'F';
    filter_state.magic1 = 'L';
    filter_state.version = 1;

    filter_dirty = true;
    filter_save_after_ms = millis() + 1500UL;
  } else
    filter_saved_revision = filter_revision;
  filter_last_ms = millis();
  filter_checkpoint_ms = millis();
  fae_filters_recalculate();
}
// Acumula segundos con extraccion activa y programa checkpoints periodicos.
static void fae_filters_task() {
  const uint32_t now = millis(), elapsed = now - filter_last_ms;
  filter_last_ms = now;
  const bool on = g_fan_enabled;
  if (filter_previous_on)
    filter_fraction_ms += elapsed;
  filter_previous_on = on;
  if (filter_fraction_ms >= 1000UL) {
    const uint32_t seconds = filter_fraction_ms / 1000UL;
    filter_fraction_ms %= 1000UL;
    if (filter_state.flags & 1)
      filter_state.carbonSeconds = UINT32_MAX - filter_state.carbonSeconds < seconds
                                       ? UINT32_MAX
                                       : filter_state.carbonSeconds + seconds;
    if (filter_state.flags & 2)
      filter_state.filterSeconds = UINT32_MAX - filter_state.filterSeconds < seconds
                                       ? UINT32_MAX
                                       : filter_state.filterSeconds + seconds;
    if (filter_state.flags)
      filter_runtime_dirty = true;
    fae_filters_recalculate();
  }
  if ((uint32_t)(now - filter_checkpoint_ms) >= 300000UL) {
    filter_checkpoint_ms = now;
    if (filter_runtime_dirty) {
      filter_dirty = true;
      filter_save_after_ms = now;
    }
  }
}
// Escribe el journal de filtros por pasos; espera disponibilidad de EEPROM.
static void fae_filters_persist_task(bool config_busy) {
  if (config_busy || !eeprom_is_ready())
    return;
  if (!filter_writing) {
    if (!filter_dirty || (int32_t)(millis() - filter_save_after_ms) < 0)
      return;
    filter_dirty = false;
    filter_runtime_dirty = false;
    filter_snapshot = filter_state;
    filter_snapshot.sequence = filter_state.sequence + 1;
    filter_snapshot.crc = filter_crc(filter_snapshot);
    filter_snapshot_revision = filter_revision;
    filter_write_slot = (filter_slot + 1) % FILTER_SLOTS;
    filter_write_step = 0;
    filter_writing = true;
  }
  const uint16_t address = FILTER_EEPROM_BASE + (uint16_t)filter_write_slot * FILTER_STRIDE;
  const uint8_t *bytes = (const uint8_t *)&filter_snapshot;

  if (filter_write_step < 2)
    EEPROM.update(address + filter_write_step, 0);
  else if (filter_write_step < sizeof(FilterRecord))
    EEPROM.update(address + filter_write_step, bytes[filter_write_step]);
  else if (filter_write_step < sizeof(FilterRecord) + 2)
    EEPROM.update(address + filter_write_step - sizeof(FilterRecord),
                  bytes[filter_write_step - sizeof(FilterRecord)]);
  else {
    FilterRecord verify;
    EEPROM.get(address, verify);
    filter_write_failed =
        !filter_record_valid(verify) || memcmp(&verify, &filter_snapshot, sizeof(verify)) != 0;
    if (!filter_write_failed) {
      filter_slot = filter_write_slot;
      filter_state.sequence = verify.sequence;
      filter_saved_revision = filter_snapshot_revision;
    }
    filter_writing = false;
    return;
  }
  ++filter_write_step;
}

// Publica AA5B con estimaciones y programa; solo envia tramas completas.
static void fae_filters_lcd_task() {
  static uint32_t last = 0;
  static uint8_t seq = 0;
  const uint32_t now = millis();
  if ((uint32_t)(now - last) < 1000UL || Serial3.availableForWrite() < 16)
    return;
  uint8_t p[16] = {0xAA, 0x5B};
  p[2] = fae.filterLife;
  p[3] = fae.filterLife >> 8;
  p[4] = fae.filterSat;
  p[5] = fae.filterSat >> 8;
  p[6] = filter_state.carbonHours;
  p[7] = filter_state.carbonHours >> 8;
  p[8] = filter_state.filterHours;
  p[9] = filter_state.filterHours >> 8;
  p[10] = fae_filter_flags();
  p[12] = seq++;

  p[11] = fae.suctionLevel + 1;
  p[13] = fae_program_to_bus(fae.suctionLevel) + 1;
  p[14] = 0xA1;
  for (uint8_t i = 0; i < 15; ++i)
    p[15] ^= p[i];
  Serial3.write(p, sizeof(p));
  last = now;
}

#define P02_BCC_SEED 0x01
// ============================================================================
// TRANSMISION JBC: XOR, escape DLE y respuestas de modulo.
// ============================================================================
#define P02_MAX_PAY 64

// XOR de transmision con la semilla existente; no variar durante esta limpieza.
static uint8_t bcc_calc_xor(const uint8_t *p, uint8_t n) {
  uint8_t b = P02_BCC_SEED;
  for (uint8_t i = 0; i < n; i++)
    b ^= p[i];
  return b;
}
// Duplica los bytes DLE del payload dentro del limite del buffer de salida.
static uint8_t stuff_bytes(const uint8_t *in, uint8_t n, uint8_t *out, uint8_t outMax) {
  uint8_t o = 0;
  for (uint8_t i = 0; i < n && o < outMax; i++) {
    uint8_t b = in[i];
    out[o++] = b;
    if (b == DLE && o < outMax)
      out[o++] = DLE;
  }
  return o;
}
// Construye P02 y conserva la espera JbcUart.flush() de la version de referencia.
static void send_p02(const uint8_t *payload, uint8_t n) {
  if (!payload || n < 5 || n > P02_MAX_PAY)
    return;

  if(module_reconnect.silent() && payload[0]==ADDR_MSE)return;
  uint8_t bcc = bcc_calc_xor(payload, n);
  static uint8_t txBuf[128];
  uint8_t o = 0;

  txBuf[o++] = DLE;
  txBuf[o++] = STX;
  o += stuff_bytes(payload, n, txBuf + o, sizeof(txBuf) - o - 3);
  txBuf[o++] = bcc;
  txBuf[o++] = DLE;
  txBuf[o++] = ETX;

  JbcUart.write(txBuf, o);
  JbcUart.flush();
#if DBG_SHOW_TX
  if (n >= 4) {
    Serial.print(F("[TX] src=0x"));
    Serial.print(payload[0], HEX);
    Serial.print(F(" dst=0x"));
    Serial.print(payload[1], HEX);
    Serial.print(F(" fid=0x"));
    Serial.print(payload[2], HEX);
    Serial.print(F(" ctrl=0x"));
    Serial.println(payload[3], HEX);
  }
#endif
}

// Envia un byte del handshake BASE por el puerto JBC.
static inline void tx_base(uint8_t b) {
  JbcUart.write(&b, 1);
}

// Responde ACK con el FID de la peticion y la direccion del modulo correspondiente.
static void mod_send_ack(uint8_t mod, uint8_t dst, uint8_t fid, uint8_t code = 0x06) {
  uint8_t pl[] = {(uint8_t)(mod == MOD_FAE ? fae.addr : ADDR_MSE), dst, fid, M_ACK, 0x01, code};
  send_p02(pl, sizeof(pl));
}
// Responde al handshake de familia manteniendo el formato existente.
static void send_hs_ack_p02(uint8_t mod, uint8_t dst) {
  uint8_t pl[] = {(uint8_t)(mod == MOD_FAE ? fae.addr : ADDR_MSE), dst, FID_HS, M_HS, 0x01, 0x06};
  send_p02(pl, sizeof(pl));
}

// Publica la identidad del modulo. El buffer admite hasta 32 bytes de cadena.
static void send_firmware(uint8_t mod, uint8_t dst, uint8_t fid) {
  uint8_t pl[5 + 32];
  uint8_t o = 0, len;
  pl[o++] = (mod == MOD_FAE ? fae.addr : ADDR_MSE);
  pl[o++] = dst;
  pl[o++] = fid;
  pl[o++] = M_FIRMWARE;
  if (mod == MOD_FAE) {
    len = FAE_FW_LEN;
    pl[o++] = len;
    memcpy_P(&pl[o], FAE_FW_STR, len);
  } else {
    len = g_suction_identity_mode==SUCTION_MVE?MVE_FW_LEN:MSE_FW_LEN;
    pl[o++] = len;
    memcpy_P(&pl[o],g_suction_identity_mode==SUCTION_MVE?MVE_FW_STR:MSE_FW_STR,len);
  }
  send_p02(pl, (uint8_t)(o + len));
}
// Devuelve la identidad persistida FAE o la identidad constante MSE.
static void send_deviceid(uint8_t mod, uint8_t dst, uint8_t fid) {
  uint8_t pl[5 + FAE_DEVID_LEN];
  uint8_t o = 0;
  pl[o++] = (mod == MOD_FAE ? fae.addr : ADDR_MSE);
  pl[o++] = dst;
  pl[o++] = fid;
  pl[o++] = M_R_DEVICEID;
  if (mod == MOD_FAE) {
    pl[o++] = FAE_DEVID_LEN;
    memcpy(&pl[o], fae.dev_id, FAE_DEVID_LEN);
  } else {
    pl[o++] = MSE_DEVID_LEN;
    memcpy_P(&pl[o],g_suction_identity_mode==SUCTION_MVE?MVE_DEVID_STR:MSE_DEVID_STR,MSE_DEVID_LEN);
  }
  send_p02(pl, (uint8_t)(o + (mod == MOD_FAE ? FAE_DEVID_LEN : MSE_DEVID_LEN)));
}

// Construye la respuesta de lectura JBC con longitud explicita.
static void send_read_reply(uint8_t mod, uint8_t dst, uint8_t fid, uint8_t ctrl, const uint8_t *d,
                            uint8_t n) {
  uint8_t pl[5 + 16];
  uint8_t o = 0;
  pl[o++] = (mod == MOD_FAE ? fae.addr : ADDR_MSE);
  pl[o++] = dst;
  pl[o++] = fid;
  pl[o++] = ctrl;
  pl[o++] = n;
  if (n) {
    memcpy(pl + o, d, n);
    o += n;
  }
  send_p02(pl, o);
}

// Compone los bits de estado MSE usados por su telemetria.
static uint8_t mse_status_bits() {
  uint8_t s = 0;
  if (g_suction_on || (local_control.mask&1))
    s |= (1 << ST_BIT_SUCTION_ON);
  if (g_clogged)
    s |= (1 << ST_BIT_CLOGGED);
  if (g_filter_sat)
    s |= (1 << ST_BIT_FILTER_SAT);
  if (g_leakage)
    s |= (1 << ST_BIT_LEAKAGE);
  return s;
}
// Obtiene valores y alarmas MSE; conserva las simulaciones de prueba existentes.
static void mse_telemetry_values(uint8_t *vac, uint16_t *statErr) {
  if (g_clogged) {
    *vac = ALM_VAC_CLOGGED;
    *statErr = ALM_ERR_CLOGGED;
  } else if (g_filter_sat) {
    *vac = ALM_VAC_FILTER_SAT;
    *statErr = ALM_ERR_FILTER_SAT;
  } else {
    *vac = g_vacuum_level;
    *statErr = 0;
  }
}
// Responde a 0xB0 con el formato MSE implementado en este proyecto.
static void mse_send_telemetry(uint8_t dst, uint8_t fid) {
  uint8_t vac;
  uint16_t err;
  mse_telemetry_values(&vac, &err);
  uint8_t pl[] = {ADDR_MSE,
                  dst,
                  fid,
                  CTRL_TELEMETRY,
                  0x04,
                  vac,
                  mse_status_bits(),
                  (uint8_t)(err & 0xFF),
                  (uint8_t)(err >> 8)};
  send_p02(pl, sizeof(pl));
}

// Valor 2 reservado del estado antiguo; conservar los valores numericos del enum.
enum TriggerState : uint8_t { TRG_IDLE = 0, TRG_ACTIVE, TRG_DEGLITCH, TRG_POSTPURGE };
static TriggerState g_trg_state = TRG_IDLE;
uint32_t g_trigger_watchdog_ms = 0;
static uint16_t g_mse_trigger_timeout_ms = 400;
// Diagnostico de comandos MSE B1, consultable sin imprimir desde el receptor.
static uint32_t trigger_on_count=0,trigger_off_count=0,trigger_other_count=0;
static uint32_t trigger_last_ms=0;
static uint8_t trigger_last_len=0,trigger_last_v=255,trigger_last_second=255;
static bool trigger_seen=false;
static uint8_t trigger_report_line=3;
static uint32_t trigger_report_on,trigger_report_off,trigger_report_other,trigger_report_age;
static uint16_t trigger_report_timeout;
static uint8_t trigger_report_len,trigger_report_v,trigger_report_second;
static void trigger_capture_start(uint32_t now);


// Watchdog MSE configurable (100..10000 ms) y fin de purga independiente.
static void mse_trigger_task() {
  const uint32_t now = millis();

  if (g_trg_state == TRG_ACTIVE) {
    if ((uint32_t)(now - g_trigger_watchdog_ms) > g_mse_trigger_timeout_ms) {
      alert_trigger_until = now + ALERT_EVENT_HOLD_MS;
      ++console_watchdog_total;

      trigger_capture_start(now); // Fijar estado y contadores antes de iniciar purga.
      g_trg_state = TRG_POSTPURGE;
      g_suction_on = false;
      g_relay_off_deadline = now + g_mse_purge_ms;
      console_events.push(CE_TRIGGER, ADDR_MSE, 0,
                          (uint32_t)(now-g_trigger_watchdog_ms), g_mse_trigger_timeout_ms);
    }
  }

  if (g_trg_state == TRG_POSTPURGE) {
    if ((int32_t)(now - g_relay_off_deadline) >= 0) {
      g_trg_state = TRG_IDLE;
      g_relay_off_deadline = 0;
      relay_set(false);
    }
  }
}

// Sensor de vacio validado por especificacion. Calibracion fisica aun pendiente.
#define VAC_SENSOR_PIN A0
#include "VacuumSensor.h"
static VacuumSensor vacuum_sensor;
static bool g_vac_fault = true;
static uint32_t g_vac_last_ms = 0;

// Mediana de tres lecturas, EMA y validacion. No regula ni conmuta la bomba.
static void mse_vacuum_task() {
  const uint32_t now = millis();
  if ((uint32_t)(now - g_vac_last_ms) < VAC_PERIOD_MS) return;
  g_vac_last_ms = now;
  const uint16_t a = analogRead(VAC_SENSOR_PIN);
  const uint16_t b = analogRead(VAC_SENSOR_PIN);
  const uint16_t c = analogRead(VAC_SENSOR_PIN);
  vacuum_sensor.sample(now, a, b, c);
  g_vac_fault = !vacuum_sensor.valid(now);
  // Un fallo nunca conserva el valor anterior como si siguiera siendo una medida.
  g_vacuum_level = vacuum_sensor.percent(now);
  g_leakage = (g_trg_state == TRG_ACTIVE) && !g_vac_fault && (g_vacuum_level < 15);
}

static void schedule_cfg_save();
static void addresses_task();
static void persist_save_fae_devid();

// Actualiza trabajo/continuo/retardo y refleja la fecha limite para el LCD heredado.
static void fae_task() {
  fae_work.tick(millis(), fae.continuous != 0);
  g_fae_relay_off_deadline = fae_work.tail ? fae_work.deadline : 0;
  relay2_set(fae_work.on || (local_control.mask&2));
}
// Cancela trabajo, continuo y retardo; no modifica la bomba MSE.
static void fae_work_reset() {
  local_control.clear(2);
  fae.intakeWork = fae.continuous = 0;
  fae_work.reset();
  fae_task();
}

// Se incluye aqui porque necesita estados de actuadores, EEPROM y tipos anteriores.
#include "UsageCounters.h"

// Combina alarmas persistentes y eventos temporales sin mezclar avisos MSE/FAE.
static void alerts_update_task() {
  static bool sensorTracking = false, leakTracking = false;
  static uint32_t sensorSince = 0, leakSince = 0;
  const uint32_t now = millis();
  uint16_t mse = 0;
  if (g_filter_sat)
    mse |= ALERT_MSE_FILTER_WARN;
  if (g_clogged)
    mse |= ALERT_MSE_FILTER_BLOCK;
  if (alerts_delayed(g_vac_fault, now, ALERT_SENSOR_DELAY_MS, sensorTracking, sensorSince))
    mse |= ALERT_MSE_SENSOR;

  if (alerts_delayed(g_leakage && !g_vac_fault, now, ALERT_LEAK_DELAY_MS, leakTracking, leakSince))
    mse |= ALERT_MSE_LEAK;
  if (alerts_deadline_active(now, alert_trigger_until))
    mse |= ALERT_MSE_TRIGGER;
  lcd_mse_alerts = mse;
  lcd_fae_alerts =
      alerts_fae_bits(filter_state.flags, fae.filterLife, fae.filterSat, fae.statError);
  if (g_fan_tach_fault || g_fan2_fault)
    lcd_fae_alerts |= 0x0020;
  lcd_bus_alerts = 0;
  if (alerts_deadline_active(now, alert_bcc_mse_until))
    lcd_bus_alerts |= 8;
  if (alerts_deadline_active(now, alert_bcc_fae_until))
    lcd_bus_alerts |= 16;

  if (g_mse_last_rx_ms && (uint32_t)(now - g_mse_last_rx_ms) > LINK_TIMEOUT_MS)
    lcd_bus_alerts |= 2;
  if (g_fae_last_rx_ms && (uint32_t)(now - g_fae_last_rx_ms) > LINK_TIMEOUT_MS)
    lcd_bus_alerts |= 4;
  if (alerts_deadline_active(now, alert_demo_until)) {
    lcd_mse_alerts |= alert_demo_mse;
    lcd_fae_alerts |= alert_demo_fae;
    lcd_bus_alerts |= alert_demo_bus;
  }
}
// Publica AA5D con mascaras de alerta y XOR, sin esperar espacio en TX.
static void alerts_lcd_task() {
  static uint32_t last = 0;
  static uint8_t sequence = 0;
  const uint32_t now = millis();
  if ((uint32_t)(now - last) < 250UL || Serial3.availableForWrite() < 16)
    return;
  uint8_t p[16] = {0xAA, 0x5D, 1};
  p[3] = sequence++;
  p[4] = (uint8_t)lcd_mse_alerts;
  p[5] = (uint8_t)(lcd_mse_alerts >> 8);
  p[6] = (uint8_t)lcd_fae_alerts;
  p[7] = (uint8_t)(lcd_fae_alerts >> 8);
  p[8] = (uint8_t)fae.statError;
  p[9] = (uint8_t)(fae.statError >> 8);
  p[10] = lcd_bus_alerts;
  p[11] = alerts_deadline_active(now, alert_demo_until) ? 1 : 0;
  p[12] = (uint8_t)alert_bcc_count;
  p[13] = (uint8_t)(alert_bcc_count >> 8);
  for (uint8_t i = 0; i < 15; ++i)
    p[15] ^= p[i];
  Serial3.write(p, sizeof(p));
  last = now;
}
// Selecciona una demostracion temporal de alertas del LCD desde consola.
static void alerts_demo_command(const char *name) {
  uint16_t mse = 0, faeBits = 0;
  uint8_t bus = 0;
  if (!strcmp(name, "off")) {
    alert_demo_until = 0;
    alert_demo_mse = 0;
    alert_demo_fae = 0;
    alert_demo_bus = 0;
    Serial.println(F("[ALERT TEST] desactivado"));
    return;
  }
  if (!strcmp(name, "carbon"))
    faeBits = ALERT_FAE_CARBON_WARN;
  else if (!strcmp(name, "agotado"))
    faeBits = ALERT_FAE_CARBON_EMPTY;
  else if (!strcmp(name, "satura"))
    faeBits = ALERT_FAE_FILTER_WARN;
  else if (!strcmp(name, "saturaalta"))
    faeBits = ALERT_FAE_FILTER_HIGH;
  else if (!strcmp(name, "ventilador"))
    faeBits = 0x0020;
  else if (!strcmp(name, "sensor"))
    mse = ALERT_MSE_SENSOR;
  else if (!strcmp(name, "fuga"))
    mse = ALERT_MSE_LEAK;
  else if (!strcmp(name, "gatillo"))
    mse = ALERT_MSE_TRIGGER;
  else if (!strcmp(name, "bcc"))
    bus = 24;
  else if (!strcmp(name, "bccmse"))
    bus = 8;
  else if (!strcmp(name, "bccfae"))
    bus = 16;
  else {
    Serial.println(F(
        "alerttest carbon|agotado|satura|saturaalta|ventilador|sensor|fuga|gatillo|bcc|bccmse|bccfae|off"));
    return;
  }
  alert_demo_mse = mse;
  alert_demo_fae = faeBits;
  alert_demo_bus = bus;
  alert_demo_until = millis() + 10000UL;
  Serial.println(F("[ALERT TEST] 10 segundos; solo LCD, sin cambiar contadores ni reles"));
}

// Atiende consultas FAE. La toma auxiliar no implementada devuelve cero.
static void fae_handle_read(uint8_t reply_to, uint8_t fid, uint8_t ctrl, const uint8_t *data,
                            uint8_t len_field) {
  uint8_t out[4];
  uint8_t olen = 0;

  uint8_t req_port = (len_field >= 1 && data != nullptr) ? data[0] : 0x00;
  uint8_t req_intake = (len_field >= 2 && data != nullptr) ? data[1] : 0x00;

  switch (ctrl) {
  case FE_M_R_SUCTIONLEVEL: {
    out[0] = fae_program_to_bus(fae.suctionLevel);
    olen = 1;
    static uint8_t lastProgram = 0xFF;
    if (lastProgram != fae.suctionLevel) {
      Serial.print(F("[FAE PROG READ 0x30] local="));
      Serial.print(fae.suctionLevel);
      Serial.print(F(" bus="));
      Serial.println(out[0]);
      lastProgram = fae.suctionLevel;
    }
  } break;
  case FE_M_R_FLOW: {
    out[0] = 0x64;
    out[1] = 0x00;
    olen = 2;
  } break;
  case FE_M_R_SPEED: {
    out[0] = 0x00;
    out[1] = 0x00;
    olen = 2;
  } break;
  case FE_M_R_SELECTFLOW: {
    uint16_t v = fae.selectFlow;
    out[0] = v & 0xFF;
    out[1] = v >> 8;
    olen = 2;
  } break;
  case FE_M_R_STANDINTAKES: {
    out[0] = 0;
    olen = 1;
  } break;

  case FE_M_R_INTAKEACTIVATION: {
    if (req_port != 0 || req_intake > 1)
      break;
    out[0] = req_intake == 0 ? fae.intakeWork : 0;
    out[1] = req_port;
    out[2] = req_intake;
    olen = 3;
  } break;

  case FE_M_R_SUCTIONDELAY: {

    if (req_port != 0 || req_intake > 1)
      break;
    uint16_t v = req_intake == 0 ? fae.delaySecWork : 0;
    out[0] = v & 0xFF;
    out[1] = v >> 8;
    out[2] = req_port;
    out[3] = req_intake;
    olen = 4;
  } break;

  case FE_M_R_DELAYTIME: {

    if (req_port != 0 || req_intake > 1)
      break;
    uint16_t v = req_intake == 0 ? fae.delaySecWork : 0;
    out[0] = v & 0xFF;
    out[1] = v >> 8;
    out[2] = req_port;
    out[3] = req_intake;
    olen = 4;
  } break;

  case FE_M_R_PEDALMODE: {
    out[0] = fae.pedalMode;
    out[1] = req_port;
    olen = 2;
  } break;

  case FE_M_R_ACTIVATIONPEDAL: {
    out[0] = fae.pedalAct;
    out[1] = 0;
    olen = 2;
  } break;

  case FE_M_R_FILTERSTATUS: {
    uint16_t v = fae.filterLife;
    out[0] = v & 0xFF;
    out[1] = v >> 8;
    olen = 2;
  } break;

  case FE_M_R_FILTERSAT: {
    uint16_t v = fae.filterSat;
    out[0] = v & 0xFF;
    out[1] = v >> 8;
    olen = 2;
  } break;

  case FE_M_R_CONNECTEDPEDAL: {
    out[0] = 1;
    out[1] = 0;
    olen = 2;
  } break;
  case FE_M_R_CONTINUOUSSUCTION: {
    out[0] = fae.continuous;
    olen = 1;
  } break;
  case FE_M_R_STATERROR: {
    uint16_t v = fae.statError;
    out[0] = v & 0xFF;
    out[1] = v >> 8;
    olen = 2;
  } break;
  default:
    break;
  }
  if (olen)
    send_read_reply(MOD_FAE, reply_to, fid, ctrl, out, olen);
}

// Valida las escrituras antes de aplicarlas; una toma auxiliar nunca activa trabajo.
static bool fae_handle_write(uint8_t reply_to, uint8_t fid, uint8_t ctrl, const uint8_t *data,
                             uint8_t len_field) {
  switch (ctrl) {
  case FE_M_R_RESETFILTER:

    fae_filter_reset_carbon();
    Serial.println(F("[FAE FILTER] Carbon restablecido (CTRL 0x42)"));
    mod_send_ack(MOD_FAE, reply_to, fid);
    return true;

  case FE_M_W_SUCTIONLEVEL:
    if (len_field >= 1 && data) {
      const uint8_t raw = data[0];
      Serial.print(F("[FAE PROG WRITE 0x31] bus="));
      Serial.print(raw);
      Serial.print(F(" len="));
      Serial.println(len_field);
      if (raw > 3) {

        Serial.println(F("[FAE PROG] codigo fuera de tabla; no aplicado"));
        mod_send_ack(MOD_FAE, reply_to, fid);
        return true;
      }
      const uint8_t level = fae_program_from_bus(raw);
      Serial.print(F("[FAE PROG] local="));
      Serial.println(level);
      const bool changed = fae.suctionLevel != level;
      fae.suctionLevel = level;
      mod_send_ack(MOD_FAE, reply_to, fid);
      if (changed)
        schedule_cfg_save();
      return true;
    }
    break;
  case FE_M_W_SELECTFLOW:
    if (len_field >= 2 && data) {
      uint16_t v = (uint16_t)(data[0] | (data[1] << 8));
      v = fae_custom_flow_clamp(v);
      const bool changed = fae.selectFlow != v;
      fae.selectFlow = v;
      mod_send_ack(MOD_FAE, reply_to, fid);
      if (changed)
        schedule_cfg_save();
      return true;
    }
    break;
  case FE_M_W_INTAKEACTIVATION:
    if (data && (len_field == 2 || len_field == 3) && data[0] <= 1 && data[1] == 0 &&
        (len_field == 2 || data[2] == 0)) {
      fae_work_set(data[0] != 0);
      mod_send_ack(MOD_FAE, reply_to, fid);
      return true;
    }
    return false;
  case FE_M_W_CONTINUOUSSUCTION:
    if (data && len_field == 1 && data[0] <= 1) {
      fae.continuous = data[0];
      fae_task();
      mod_send_ack(MOD_FAE, reply_to, fid);
      return true;
    }
    return false;
  case FE_M_W_SUCTIONDELAY:
    if (len_field >= 2 && data) {

      if (len_field == 3)
        return false;
      const uint8_t selector = len_field >= 4 ? data[3] : 0;
      if (selector != 0 || (len_field >= 4 && data[2] != 0))
        return false;
      uint16_t v = (uint16_t)data[0] | ((uint16_t)data[1] << 8);
      const uint16_t maximum = 300;
      if (v > maximum)
        v = maximum;
      uint16_t &target = fae.delaySecWork;
      const bool changed = target != v;
      target = v;
      mod_send_ack(MOD_FAE, reply_to, fid);
      if (changed)
        schedule_cfg_save();
      return true;
    }
    break;
  default:
    break;
  }
  return false;
}

static void handle_frame(const uint8_t *f, uint8_t n);

// ============================================================================
// RECEPCION JBC: parser, handshake y diagnostico RAW/BCC.
// ============================================================================
enum RxState : uint8_t { RX_WAIT_DLE, RX_WAIT_STX, RX_IN_FRAME };
static RxState g_rx_state = RX_WAIT_DLE;
static uint8_t g_pay[P02_MAX_PAY];
static uint8_t g_pay_len = 0;
static bool g_in_escape = false;
static bool g_have_len = false;
static uint8_t g_data_len = 0;
static uint32_t g_t_last_rx = 0;
static bool g_link_up = false;

#if DBG_SHOW_ERR
static uint8_t rx_diag_ring[128], rx_diag_ring_pos = 0, rx_diag_ring_count = 0;
static uint8_t rx_diag_pre[64], rx_diag_post[32], rx_diag_body[P02_MAX_PAY];
static uint8_t rx_diag_pre_count = 0, rx_diag_post_count = 0, rx_diag_body_count = 0;
static uint8_t rx_diag_bcc = 0, rx_diag_s0 = 0, rx_diag_s1 = 0;
static uint16_t rx_diag_dropped = 0, rx_diag_text_len = 0, rx_diag_text_pos = 0;
static uint32_t rx_diag_started = 0;
static bool rx_diag_pending = false, rx_diag_formatted = false;
static char rx_diag_text_buffer[768];

struct BccConsoleEvent {
  uint32_t at;
  uint8_t src, dst, module, bcc, s0, s1, len;
};
static BccConsoleEvent rx_diag_queue[16];
static uint8_t rx_diag_queue_head = 0, rx_diag_queue_count = 0, rx_diag_module = 0;
static uint16_t rx_diag_overflow = 0;
static bool rx_diag_overflow_report = false;

// Conserva un anillo RAW de bytes leidos por software, no una captura electrica.
static void rx_diag_record(uint8_t by) {
  rx_diag_ring[rx_diag_ring_pos] = by;
  rx_diag_ring_pos = (rx_diag_ring_pos + 1) & 127;
  if (rx_diag_ring_count < 128)
    ++rx_diag_ring_count;
  if (rx_diag_pending && !rx_diag_formatted && rx_diag_post_count < sizeof(rx_diag_post))
    rx_diag_post[rx_diag_post_count++] = by;
}
// Captura un BCC invalido o encola su resumen si ya existe un diagnostico pendiente.
static void rx_diag_capture(uint8_t received, uint8_t seed0, uint8_t seed1) {
  if (rx_diag_pending || rx_diag_queue_count || rx_diag_overflow_report) {
    if (rx_diag_queue_count < 16) {
      BccConsoleEvent &e = rx_diag_queue[(rx_diag_queue_head + rx_diag_queue_count) & 15];
      e.at = millis();
      e.src = g_pay[0];
      e.dst = g_pay[1];
      e.module = bcc_module(e.dst);
      e.bcc = received;
      e.s0 = seed0;
      e.s1 = seed1;
      e.len = g_pay_len;
      ++rx_diag_queue_count;
    } else {
      ++rx_diag_overflow;
      rx_diag_overflow_report = true;
    }
    ++rx_diag_dropped;
    return;
  }
  rx_diag_module = bcc_module(g_pay[1]);
  rx_diag_body_count = g_pay_len;
  memcpy(rx_diag_body, g_pay, rx_diag_body_count);
  rx_diag_pre_count =
      rx_diag_ring_count < sizeof(rx_diag_pre) ? rx_diag_ring_count : sizeof(rx_diag_pre);
  for (uint8_t i = 0; i < rx_diag_pre_count; ++i)
    rx_diag_pre[i] = rx_diag_ring[(rx_diag_ring_pos + 128 - rx_diag_pre_count + i) & 127];
  rx_diag_post_count = 0;
  rx_diag_bcc = received;
  rx_diag_s0 = seed0;
  rx_diag_s1 = seed1;
  rx_diag_started = millis();
  rx_diag_pending = true;
  rx_diag_formatted = false;
}
// Anade un caracter al buffer de diagnostico respetando su capacidad.
static void rx_diag_char(char c) {
  if (rx_diag_text_len < sizeof(rx_diag_text_buffer) - 1)
    rx_diag_text_buffer[rx_diag_text_len++] = c;
}
// Copia texto desde flash al buffer de diagnostico.
static void rx_diag_literal(const char *flashText) {
  for (;;) {
    const char c = (char)pgm_read_byte(flashText++);
    if (!c)
      return;
    rx_diag_char(c);
  }
}
// Formatea un byte como dos digitos hexadecimales.
static void rx_diag_hex(uint8_t value) {
  const uint8_t hi = value >> 4, lo = value & 15;
  rx_diag_char((char)(hi < 10 ? '0' + hi : 'A' + hi - 10));
  rx_diag_char((char)(lo < 10 ? '0' + lo : 'A' + lo - 10));
}
// Formatea un entero sin reservar cadenas dinamicas.
static void rx_diag_dec(uint32_t value) {
  char digits[10];
  uint8_t count = 0;
  do {
    digits[count++] = (char)('0' + value % 10);
    value /= 10;
  } while (value && count < sizeof(digits));
  while (count)
    rx_diag_char(digits[--count]);
}
// Anade una secuencia hexadecimal al informe RAW.
static void rx_diag_bytes(const uint8_t *data, uint8_t count) {
  for (uint8_t i = 0; i < count; ++i) {
    rx_diag_hex(data[i]);
    rx_diag_char(' ');
  }
  rx_diag_literal(PSTR("\r\n"));
}
// Anade origen, destino y atribucion de modulo al diagnostico BCC.
static void rx_diag_address(uint8_t src, uint8_t dst, uint8_t module) {
  rx_diag_literal(PSTR(" src=0x"));
  rx_diag_hex(src);
  rx_diag_literal(PSTR(" dst=0x"));
  rx_diag_hex(dst);
  rx_diag_literal(PSTR(" modulo="));
  if (module == 1)
    rx_diag_literal(PSTR("MSE"));
  else if (module == 2)
    rx_diag_literal(PSTR("FAE"));
  else
    rx_diag_literal(PSTR("NO_IDENTIFICADO"));
}
// Vacia diagnosticos de baja prioridad segun espacio USB; no descarta RX de JBC.
static void rx_diag_task() {
  if (JbcUart.available())
    return;
  if (!rx_diag_pending) {
    if (!rx_diag_queue_count && !rx_diag_overflow_report)
      return;
    rx_diag_text_len = 0;
    rx_diag_text_pos = 0;
    if (rx_diag_queue_count) {
      const BccConsoleEvent e = rx_diag_queue[rx_diag_queue_head];
      rx_diag_queue_head = (rx_diag_queue_head + 1) & 15;
      --rx_diag_queue_count;
      rx_diag_literal(PSTR("[ERR] BCC rx=0x"));
      rx_diag_hex(e.bcc);
      rx_diag_literal(PSTR(" calc_s0=0x"));
      rx_diag_hex(e.s0);
      rx_diag_literal(PSTR(" calc_s1=0x"));
      rx_diag_hex(e.s1);
      rx_diag_literal(PSTR(" RealLen="));
      rx_diag_dec(e.len);
      rx_diag_literal(PSTR(" atMs="));
      rx_diag_dec(e.at);
      rx_diag_address(e.src, e.dst, e.module);
      rx_diag_literal(PSTR(" RAW=omitido_por_cola\r\n"));
    } else {
      rx_diag_literal(PSTR("[ERR] BCC consola_saturada eventos_sin_detalle="));
      rx_diag_dec(rx_diag_overflow);
      rx_diag_literal(PSTR("\r\n"));
      rx_diag_overflow_report = false;
      rx_diag_overflow = 0;
    }
    rx_diag_text_buffer[rx_diag_text_len] = '\0';
    rx_diag_pending = true;
    rx_diag_formatted = true;
  }
  if (!rx_diag_formatted) {
    if (rx_diag_post_count < sizeof(rx_diag_post) && (uint32_t)(millis() - rx_diag_started) < 10UL)
      return;
    rx_diag_text_len = 0;
    rx_diag_text_pos = 0;
    rx_diag_literal(PSTR("[ERR] BCC rx=0x"));
    rx_diag_hex(rx_diag_bcc);
    rx_diag_literal(PSTR(" calc_s0=0x"));
    rx_diag_hex(rx_diag_s0);
    rx_diag_literal(PSTR(" calc_s1=0x"));
    rx_diag_hex(rx_diag_s1);
    rx_diag_literal(PSTR(" RealLen="));
    rx_diag_dec(rx_diag_body_count);
    rx_diag_literal(PSTR(" atMs="));
    rx_diag_dec(rx_diag_started);
    rx_diag_literal(PSTR(" diagDropped="));
    rx_diag_dec(rx_diag_dropped);
    rx_diag_address(rx_diag_body[0], rx_diag_body[1], rx_diag_module);
    rx_diag_literal(PSTR("\r\n[ERR DATA] "));
    rx_diag_bytes(rx_diag_body, rx_diag_body_count);
    rx_diag_literal(PSTR("[RAW PRE] "));
    rx_diag_bytes(rx_diag_pre, rx_diag_pre_count);
    rx_diag_literal(PSTR("[RAW POST] "));
    rx_diag_bytes(rx_diag_post, rx_diag_post_count);
    rx_diag_text_buffer[rx_diag_text_len] = '\0';
    rx_diag_formatted = true;
  }
  const int space = Serial.availableForWrite();
  if (space <= 0)
    return;
  uint16_t count = rx_diag_text_len - rx_diag_text_pos;
  if (count > 16)
    count = 16;
  if (count > (uint16_t)space)
    count = (uint16_t)space;
  Serial.write((const uint8_t *)rx_diag_text_buffer + rx_diag_text_pos, count);
  rx_diag_text_pos += count;
  if (rx_diag_text_pos == rx_diag_text_len)
    rx_diag_pending = false;
}
#else
// Conserva un anillo RAW de bytes leidos por software, no una captura electrica.
static inline void rx_diag_record(uint8_t) {}
// Captura un BCC invalido o encola su resumen si ya existe un diagnostico pendiente.
static inline void rx_diag_capture(uint8_t, uint8_t, uint8_t) {}
// Vacia diagnosticos de baja prioridad segun espacio USB; no descarta RX de JBC.
static inline void rx_diag_task() {}
#endif

// Reinicia solo el estado del parser, sin vaciar el puerto de recepcion.
static inline void rx_reset() {
  g_rx_state = RX_WAIT_DLE;
  g_pay_len = 0;
  g_in_escape = false;
  g_have_len = false;
  g_data_len = 0;

  memset(g_pay, 0, sizeof(g_pay));
}

// Valida longitud/BCC de un cuerpo recibido y entrega solo las tramas aceptadas.
static void rx_accept_byte(uint8_t by) {
  if (g_pay_len >= sizeof(g_pay)) {
    suction_packets.record(millis(),g_pay,g_pay_len,SuctionPacketTrace::PK_OVERFLOW,ADDR_MSE,module_reconnect.phase,g_trg_state);
    rx_reset();
    return;
  }
  g_pay[g_pay_len++] = by;

  if (g_pay_len == 5) {
    g_data_len = g_pay[4];

    if (g_data_len > sizeof(g_pay) - 6) {
      suction_packets.record(millis(),g_pay,g_pay_len,SuctionPacketTrace::PK_LENGTH,ADDR_MSE,module_reconnect.phase,g_trg_state);
#if DBG_SHOW_ERR
      Serial.println(F("[ERR] LEN fuera de rango"));
#endif
      rx_reset();
      return;
    }
    g_have_len = true;
  }
  if (!g_have_len || g_pay_len != 6 + g_data_len)
    return;

  const uint8_t n = g_pay_len - 1;
  const uint8_t received = g_pay[n];
  uint8_t seed0 = 0;
  for (uint8_t i = 0; i < n; ++i)
    seed0 ^= g_pay[i];
  const uint8_t seed1 = seed0 ^ 0x01;

  if (received == seed0 || received == seed1) {
    suction_packets.record(millis(),g_pay,n,SuctionPacketTrace::PK_OK,ADDR_MSE,module_reconnect.phase,g_trg_state);
    handle_frame(g_pay, n);
  } else {
    suction_packets.record(millis(),g_pay,n,SuctionPacketTrace::PK_BCC,ADDR_MSE,module_reconnect.phase,g_trg_state);
    bcc_alert_route(g_pay[1]);
    ++alert_bcc_count;
    ++console_bcc_total;
    rx_diag_capture(received, seed0, seed1);
  }

  const bool invalidBccDle = received == DLE && received != seed0 && received != seed1;

  rx_reset();
  if (invalidBccDle)
    g_rx_state = RX_WAIT_STX;
}

enum BaseState : uint8_t {
  BASE_IDLE,
  BASE_SEEN_NAK,
  BASE_SENT_SYN,
  BASE_GOT_ACK1,
  BASE_SENT_ACK2,
  BASE_GOT_SOH,
  BASE_P02_ACTIVE
};
static BaseState g_base_state = BASE_IDLE;
static uint32_t g_t_last_syn = 0;

// Limita la frecuencia de SYN durante el handshake BASE.
static void send_base_syn() {
  const uint32_t now = millis();
  if (now - g_t_last_syn < 1500)
    return;
  tx_base(M_SYN);
  g_t_last_syn = now;
}
// Envia ACK de BASE con el mismo comportamiento de la version original.
static void send_base_ack() {
  tx_base(M_ACK);
}

// Procesa el handshake de bytes sueltos hasta entrar en P02.
static void poll_rx_base() {
  while (JbcUart.available()) {
    uint8_t by = (uint8_t)JbcUart.read();
    g_t_last_rx = millis();
    if (by == DLE) {
      g_base_state = BASE_P02_ACTIVE;
      g_rx_state = RX_WAIT_STX;
      return;
    }
    switch (g_base_state) {
    case BASE_IDLE:
      if (by == M_NACK)
        g_base_state = BASE_SEEN_NAK;
      break;
    case BASE_SEEN_NAK:
      send_base_syn();
      g_base_state = BASE_SENT_SYN;
      break;
    case BASE_SENT_SYN:
      if (by == M_ACK)
        g_base_state = BASE_GOT_ACK1;
      break;
    case BASE_GOT_ACK1:
      send_base_ack();
      g_base_state = BASE_SENT_ACK2;
      break;
    case BASE_SENT_ACK2:
      if (by == SOH)
        g_base_state = BASE_GOT_SOH;
      break;
    case BASE_GOT_SOH:
      send_base_ack();
      g_base_state = BASE_P02_ACTIVE;
      g_rx_state = RX_WAIT_DLE;
#if DBG_SHOW_PROTO
      Serial.println(F("[BASE] -> modo P02"));
#endif
      return;
    case BASE_P02_ACTIVE:
      return;
    }
  }
}

// Drena UART1 y procesa delimitadores/escape DLE; recupera cabecera tras un rechazo.
static void poll_rx_p02() {
  while (JbcUart.available()) {
    const uint8_t by = (uint8_t)JbcUart.read();
    g_t_last_rx = millis();
    rx_diag_record(by);

    switch (g_rx_state) {
    case RX_WAIT_DLE:
      if (by == DLE)
        g_rx_state = RX_WAIT_STX;
      break;

    case RX_WAIT_STX:
      if (by == STX) {
        rx_reset();
        g_rx_state = RX_IN_FRAME;
      } else if (by != DLE) {
        rx_reset();
      }
      break;

    case RX_IN_FRAME:

      if (g_have_len && g_pay_len == 5 + g_data_len) {
        rx_accept_byte(by);
      } else if (!g_in_escape) {
        if (by == DLE)
          g_in_escape = true;
        else
          rx_accept_byte(by);
      } else {
        g_in_escape = false;
        if (by == DLE) {
          rx_accept_byte(DLE);
        } else if (by == STX) {
          suction_packets.record(millis(),g_pay,g_pay_len,SuctionPacketTrace::PK_RESTART,ADDR_MSE,module_reconnect.phase,g_trg_state);
          rx_reset();
          g_rx_state = RX_IN_FRAME;
        } else {
          suction_packets.record(millis(),g_pay,g_pay_len,SuctionPacketTrace::PK_ESCAPE,ADDR_MSE,module_reconnect.phase,g_trg_state);
          rx_reset();
        }
      }
      break;
    }
  }
}

// Selecciona MSE o FAE segun direccion de destino; ignora destinos ajenos.
static uint8_t module_for_dst(uint8_t dst) {
  if (dst == ADDR_MSE)
    return MOD_MSE;
  if (dst == fae.addr)
    return MOD_FAE;
  return MOD_NONE;
}

// Enruta una trama aceptada, actualiza enlaces y ejecuta la orden de su modulo.
static void handle_frame(const uint8_t *f, uint8_t n) {
  if (n < 4)
    return;
  const uint8_t src = f[0];
  const uint8_t dst = f[1];
  const uint8_t fid = f[2];
  const uint8_t ctrl = f[3];
  const uint8_t len_field = (n >= 5) ? f[4] : 0;
  const uint8_t *data = (n >= 5 && len_field) ? (f + 5) : nullptr;
  const uint8_t reply_to = (src == ADDR_MASTER) ? ADDR_MASTER : src;

  g_link_up = true;

#if DBG_SHOW_RX
  Serial.print(F("[RX] src=0x"));
  Serial.print(src, HEX);
  Serial.print(F(" dst=0x"));
  Serial.print(dst, HEX);
  Serial.print(F(" fid=0x"));
  Serial.print(fid, HEX);
  Serial.print(F(" ctrl=0x"));
  Serial.print(ctrl, HEX);
  Serial.print(F(" len="));
  Serial.println(len_field);
#endif

  // Solo se asigna un destino nuevo mediante HS explicito y validado.
  // Firmware/consultas normales pueden confirmar slots conocidos, nunca crear otros.
  if (n < 5 || n != (uint8_t)(5 + len_field)) {
    suction_packets.record(millis(),f,n,SuctionPacketTrace::PK_SHAPE,ADDR_MSE,module_reconnect.phase,g_trg_state);return;
  }
  // Silence only the suction role. Preserve known FAE traffic and global BASE.
  if(module_reconnect.silent() && dst!=fae.addr) {
    ModuleReconnect::count(module_reconnect.ignored);return;
  }
  if(module_reconnect.phase!=ModuleReconnect::NORMAL && dst==fae.addr)
    ModuleReconnect::count(module_reconnect.faeFrames);
  const bool hs = fid == FID_HS && ctrl == M_HS && src == 0x12 &&
                  len_field == 1 && data && data[0] == dst && src != dst;
  uint8_t mod = MOD_NONE;
  if (hs) mod = jbc_addresses.claim(dst, true);
  else if (src == ADDR_MASTER && ctrl == M_FIRMWARE && len_field == 0)
    mod = jbc_addresses.claim(dst, false);
  if(ADDR_MSE!=jbc_addresses.mse) {
    local_control.clear(1);
    relay_set(false); g_trg_state=TRG_IDLE; g_suction_on=false;
    g_mse_last_rx_ms=0;
  }
  if(fae.addr!=jbc_addresses.fae) {
    fae_work_reset(); fan_set_enabled(false); g_fae_last_rx_ms=0;
  }
  ADDR_MSE = jbc_addresses.mse;
  fae.addr = jbc_addresses.fae;
  fae.addr_locked = true;

  if (fid == FID_HS) {
    // Broadcast conserva la respuesta MSE existente, sin adoptar direccion.
    if (dst == ADDR_MASTER && ctrl == M_HS) mod = MOD_MSE;
    if(mod==MOD_MSE)module_reconnect.observe(ctrl,true);
    if (mod != MOD_NONE) send_hs_ack_p02(mod, reply_to);
    return;
  }
  mod = module_for_dst(dst);
  if (mod == MOD_NONE) return;
  if(mod==MOD_MSE)module_reconnect.observe(ctrl,false);
  if (mod == MOD_MSE) g_mse_last_rx_ms = millis();
  else g_fae_last_rx_ms = millis();
  if(src == ADDR_MASTER) jbc_addresses.observe(dst, ctrl, len_field, data);

  if (ctrl == CTRL_SYN_P02) {
    mod_send_ack(mod, reply_to, fid);
    return;
  }

  if (ctrl == M_FIRMWARE) {
    send_firmware(mod, reply_to, fid);
    return;
  }
  if (ctrl == M_R_DEVICEID) {
    send_deviceid(mod, reply_to, fid);
    return;
  }
  if (ctrl == M_W_DEVICEID) {
    if (mod == MOD_FAE && len_field >= 1 && data) {
      uint8_t l = len_field > FAE_DEVID_LEN ? FAE_DEVID_LEN : len_field;
      memset(fae.dev_id, 0, FAE_DEVID_LEN);
      memcpy(fae.dev_id, data, l);
      persist_save_fae_devid();
    }
    mod_send_ack(mod, reply_to, fid);
    return;
  }
  if (ctrl == M_RESET) {
    mod_send_ack(mod, reply_to, fid);
    if (mod == MOD_MSE) {
      local_control.clear(1);
      relay_set(false);
      g_trg_state = TRG_IDLE;
      g_suction_on = false;
    } else {
      fae_work_reset();
    }
    return;
  }

  if (mod == MOD_MSE) {
    switch (ctrl) {
    case CTRL_TELEMETRY:
      mse_send_telemetry(reply_to, fid);
      return;

    case CTRL_TRIGGER: {
      const uint8_t trace_before=g_trg_state;
      uint8_t v = (len_field >= 1 && data != nullptr) ? data[0] : 0xFF;
      if(!module_reconnect.trigger(v)) {
        mod_send_ack(MOD_MSE,reply_to,fid);return;
      }
      trigger_seen=true;trigger_last_ms=millis();trigger_last_len=len_field;
      trigger_last_v=v;
      trigger_last_second=(len_field>=2 && data!=nullptr)?data[1]:255;
      if(v==1)++trigger_on_count;
      else if(v==0)++trigger_off_count;
      else ++trigger_other_count;
      if (v == 1) {
        g_trg_state = TRG_ACTIVE;
        g_suction_on = true;
        g_relay_off_deadline = 0;
        g_trigger_watchdog_ms = millis();
        relay_set(true);
      } else if (v == 0) {
        if (g_trg_state == TRG_ACTIVE) {
          g_trg_state = TRG_POSTPURGE;
          g_suction_on = false;
          g_relay_off_deadline = millis() + g_mse_purge_ms;
        }
      }
      trigger_trace.record(trigger_last_ms,v,len_field,trigger_last_second,
                           src,dst,fid,trace_before,g_trg_state);
      counters_sync();
      mod_send_ack(MOD_MSE, reply_to, fid);
      return;
    }
    case CTRL_MAINT: {
#if DBG_SHOW_PROTO
      Serial.print(F("[MAINT] sub="));
      if (len_field >= 1 && data)
        Serial.println(data[0], HEX);
      else
        Serial.println(F("(sin datos)"));
#endif
      mod_send_ack(MOD_MSE, reply_to, fid);
      return;
    }
    default:
      break;
    }
  }

  if (mod == MOD_FAE) {
    if (fae_handle_write(reply_to, fid, ctrl, data, len_field))
      return;
    fae_handle_read(reply_to, fid, ctrl, data, len_field);
    return;
  }

#if DBG_SHOW_PROTO
  Serial.print(F("[?] mod="));
  Serial.print(mod);
  Serial.print(F(" ctrl=0x"));
  Serial.print(ctrl, HEX);
  Serial.print(F(" fid=0x"));
  Serial.println(fid, HEX);
#endif
  mod_send_ack(mod, reply_to, fid);
}

// AA55 cada 100 ms: estados reales, consigna FAE y cuentas atras con saturacion a 255.
static void lcd_task() {

  constexpr uint32_t LCD_INTERVAL_MS = 100;
  static uint32_t ultimoEnvio = 0;
  static uint8_t secuencia = 0;
  const uint32_t ahora = millis();

  if (ahora - ultimoEnvio < LCD_INTERVAL_MS)
    return;

  if (JbcUart.available() > 0)
    return;

  const uint8_t busMSE = g_link_up && (ahora - g_mse_last_rx_ms < LINK_TIMEOUT_MS);
  const uint8_t busFAE = g_link_up && (ahora - g_fae_last_rx_ms < LINK_TIMEOUT_MS);
  const uint8_t estadoMSE = g_pump_on;
  const uint8_t estadoFAE = g_fan_enabled;

  uint8_t purgeMSE = 0;
  uint8_t purgeFAE = 0;

  if (g_trg_state == TRG_POSTPURGE) {
    const int32_t restanteMs = (int32_t)(g_relay_off_deadline - ahora);

    if (restanteMs > 0) {
      const uint32_t decimas = ((uint32_t)restanteMs + 99UL) / 100UL;

      purgeMSE = (uint8_t)(decimas > 255UL ? 255UL : decimas);
    }
  }

  if (!fae.intakeWork && !fae.continuous && g_fae_relay_off_deadline != 0) {

    const int32_t restanteMs = (int32_t)(g_fae_relay_off_deadline - ahora);

    if (restanteMs > 0) {
      const uint32_t segundos = ((uint32_t)restanteMs + 999UL) / 1000UL;

      purgeFAE = (uint8_t)(segundos > 255UL ? 255UL : segundos);
    }
  }

  // Lectura real en porcentaje del fondo de escala -100kPa. Fallo: 0 + aviso sensor.
  const uint8_t valorMSE = g_vacuum_level;

  const uint8_t valorFAE = g_fan_override_pct ? g_fan_override_pct : fae_setpoint_percent();

  // AA55: valor MSE/FAE, bus MSE/FAE, salida MSE/FAE, purga MSE/FAE, secuencia, XOR.
  // Purga MSE en decimas; FAE en segundos. 255 significa valor saturado.
  uint8_t trama[12] = {0xAA,      0x55,      valorMSE, valorFAE, busMSE,    busFAE,
                       estadoMSE, estadoFAE, purgeMSE, purgeFAE, secuencia, 0};

  for (uint8_t i = 0; i < 11; i++) {
    trama[11] ^= trama[i];
  }

  if (Serial3.availableForWrite() < sizeof(trama))
    return;

  Serial3.write(trama, sizeof(trama));

  ultimoEnvio = ahora;
  secuencia++;
}

// Espera cooperativa del LCD: el bucle atiende JBC y sus actuadores desde el inicio.
// D3 reservado en alta impedancia, sin pulso de reset ni pull-up.
static const uint32_t LCD_STARTUP_WAIT_MS = 4000UL;
static uint32_t lcd_startup_ms = 0;
static bool lcd_ready = false;
static void lcd_init() {
  pinMode(RESET_DIABLO, INPUT);
  digitalWrite(RESET_DIABLO, LOW);
  lcd_ready = false;
  lcd_startup_ms = millis();
}
static void lcd_startup_task() {
  if (!lcd_ready && (uint32_t)(millis() - lcd_startup_ms) >= LCD_STARTUP_WAIT_MS) {
    Serial3.begin(115200, SERIAL_8N1);
    lcd_ready = true;
  }
}

// Mapa EEPROM: ajustes 0..63, identidad 64..127, filtros 128..639, contadores desde 640.
// ============================================================================
// AJUSTES PERSISTENTES: v4 con recuperacion de layouts v2/v3.
// ============================================================================
#define EEPROM_ADDR_CFG 0
#define EEPROM_ADDR_FAEID 64
#define CFG_MAGIC0 'M'
#define CFG_MAGIC1 'S'
#define CFG_VERSION 12
#define CFG_SAVE_DEBOUNCE_MS 1500UL

struct PersistDevId {
  uint8_t magic0;
  uint8_t magic1;
  uint8_t id[FAE_DEVID_LEN];
  uint8_t checksum;
};

enum SimAlarm : uint8_t { SIM_NONE = 0, SIM_WARN = 1, SIM_CRIT = 2 };

static PersistCfg cfg;
static bool cfg_dirty = false;
static uint32_t cfg_save_deadline = 0;

#pragma pack(push, 1)
struct PersistCfgV11 {
  uint8_t magic0, magic1, version, simAlarm;
  uint32_t msePurgeMs;
  uint16_t delaySecWorkFae;
  uint16_t reservedFae;
  uint8_t faeAddr, faeAddrLocked;
  uint8_t faeSuctionLevel;
  uint16_t faeSelectFlow;
  uint16_t mseTriggerTimeoutMs;
  uint16_t fan2Scale;
  uint8_t fanCount;
  uint8_t mseAddr;
  VacuumCalibration vacuum;
  uint8_t suctionMode;
  uint8_t checksum;
};
static_assert(offsetof(PersistCfg,pumpPower)==offsetof(PersistCfgV11,checksum),"v11 prefix changed");
struct PersistCfgV10 {
  uint8_t magic0, magic1, version, simAlarm;
  uint32_t msePurgeMs;
  uint16_t delaySecWorkFae, reservedFae;
  uint8_t faeAddr, faeAddrLocked, faeSuctionLevel;
  uint16_t faeSelectFlow, mseTriggerTimeoutMs, fan2Scale;
  uint8_t fanCount,mseAddr;
  VacuumCalibration vacuum;
  uint8_t checksum;
};
#pragma pack(pop)
static_assert(offsetof(PersistCfg,suctionMode)==offsetof(PersistCfgV10,checksum),"v10 prefix changed");

#pragma pack(push, 1)
struct PersistCfgV9 {
  uint8_t magic0, magic1, version, simAlarm;
  uint32_t msePurgeMs;
  uint16_t delaySecWorkFae;
  uint16_t reservedFae;
  uint8_t faeAddr, faeAddrLocked;
  uint8_t faeSuctionLevel;
  uint16_t faeSelectFlow;
  uint16_t mseTriggerTimeoutMs;
  uint16_t fan2Scale;
  uint8_t fanCount;
  uint8_t mseAddr;
  uint8_t checksum;
};
#pragma pack(pop)

#pragma pack(push, 1)
struct PersistCfgV8 {
  uint8_t magic0, magic1, version, simAlarm;
  uint32_t msePurgeMs;
  uint16_t delaySecWorkFae;
  uint16_t reservedFae;
  uint8_t faeAddr, faeAddrLocked;
  uint8_t faeSuctionLevel;
  uint16_t faeSelectFlow;
  uint16_t mseTriggerTimeoutMs;
  uint16_t fan2Scale;
  uint8_t fanCount;
  uint8_t checksum;
};
#pragma pack(pop)

#pragma pack(push, 1)
struct PersistCfgV7 {
  uint8_t magic0, magic1, version, simAlarm;
  uint32_t msePurgeMs;
  uint16_t delaySecWorkFae;
  uint16_t reservedFae;
  uint8_t faeAddr, faeAddrLocked;
  uint8_t faeSuctionLevel;
  uint16_t faeSelectFlow;
  uint16_t mseTriggerTimeoutMs;
  uint8_t checksum;
};
#pragma pack(pop)
#pragma pack(push, 1)
// Layout v4: migrar sin perder purgas, programa ni direccion.
struct PersistCfgV4 {
  uint8_t magic0, magic1, version, simAlarm;
  uint32_t msePurgeMs;
  uint16_t delaySecWorkFae, reservedFae;
  uint8_t faeAddr, faeAddrLocked, faeSuctionLevel;
  uint16_t faeSelectFlow;
  uint8_t checksum;
};
#pragma pack(pop)
static_assert(offsetof(PersistCfg, mseTriggerTimeoutMs) == offsetof(PersistCfgV4, checksum),
              "Prefijo v4 debe conservarse para migrar ajustes");

#pragma pack(push, 1)
// Layout heredado: conservar para recuperar configuraciones v3.
struct PersistCfgV3 {
  uint8_t magic0, magic1, version, simAlarm;
  uint32_t msePurgeMs;
  uint16_t delaySecWorkFae;
  uint8_t faeAddr, faeAddrLocked, faeSuctionLevel;
  uint16_t faeSelectFlow;
  uint8_t checksum;
};
#pragma pack(pop)

#pragma pack(push, 1)
// Layout heredado: conservar para recuperar configuraciones v2.
struct PersistCfgV2 {
  uint8_t magic0, magic1, version, simAlarm;
  uint16_t delaySecWorkMse, delaySecWorkFae;
  uint8_t faeAddr, faeAddrLocked, checksum;
};
#pragma pack(pop)

static uint16_t cfg_revision = 1;
static bool cfg_write_ok = true;
static bool lcd_save_pending = false;
static bool lcd_save_result = false;
static bool lcd_config_saved_done = false;
static uint32_t lcd_filter_target = 0;
static uint8_t lcd_save_seq = 0;
static uint16_t lcd_save_revision = 0;
static PersistCfg cfg_write_snapshot;
static bool cfg_writing = false;
static uint8_t cfg_write_index = 0;
static uint16_t cfg_write_revision = 0;

// Checksum XOR de los registros de configuracion e identidad persistente.
static uint8_t xor_bytes(const uint8_t *p, uint8_t n) {
  uint8_t x = 0;
  for (uint8_t i = 0; i < n; ++i)
    x ^= p[i];
  return x;
}
// Checksum del registro completo de ajustes, salvo su byte final.
static uint8_t cfg_checksum(const PersistCfg *c) {
  return xor_bytes((const uint8_t *)c, sizeof(PersistCfg) - 1);
}
// Valida ajustes v12 sin reinterpretar los registros de versiones anteriores.
static bool cfg_valid(const PersistCfg &c) {
  return c.magic0 == CFG_MAGIC0 && c.magic1 == CFG_MAGIC1 && c.version == CFG_VERSION &&
         c.checksum == cfg_checksum(&c) && c.pumpPower>=50 && c.pumpPower<=100 && c.pumpPower%5==0 && c.suctionMode<=SUCTION_MVE && vacuumCalibrationValid(c.vacuum) && c.msePurgeMs <= 300000UL && c.msePurgeMs % 100UL == 0 &&
         c.delaySecWorkFae <= 300 && (c.reservedFae & 255) >= 10 && (c.reservedFae & 255) <= 250 &&
         (c.reservedFae >> 8) >= 21 && (c.reservedFae >> 8) <= 28 && c.faeSuctionLevel <= 3 &&
         c.faeSelectFlow <= 1000 && c.simAlarm <= 2 &&
         c.mseTriggerTimeoutMs >= 100 && c.mseTriggerTimeoutMs <= 10000 &&
         c.mseTriggerTimeoutMs % 100 == 0 && c.fanCount>=1 && c.fanCount<=2 &&
         c.fan2Scale>=1000 && c.fan2Scale<=25000 && c.fan2Scale%100==0 &&
         JbcAddresses::valid(c.mseAddr) && JbcAddresses::valid(c.faeAddr) && c.mseAddr!=c.faeAddr;
}
// Validar v4 antes de copiar su prefijo; el nuevo tiempo toma el valor anterior 400 ms.
static bool cfg_migrate_v4(const PersistCfgV4 &previous, PersistCfg &target) {
  if (previous.magic0 != CFG_MAGIC0 || previous.magic1 != CFG_MAGIC1 || previous.version != 4 ||
      previous.checksum != xor_bytes((const uint8_t *)&previous, sizeof(previous) - 1))
    return false;
  PersistCfg next = {}; next.mseAddr=0x13;
  memcpy(&next, &previous, offsetof(PersistCfgV4, checksum));
  next.version = CFG_VERSION;
  next.mseTriggerTimeoutMs = 400;
  next.reservedFae = (25U<<8)|60U;
  next.fanCount=1;next.fan2Scale=6000;
  if(!JbcAddresses::valid(next.faeAddr) || next.faeAddr==next.mseAddr) next.faeAddr=FAE_ADDR_DEFAULT;
  next.vacuum=vacuumDefaults(); next.pumpPower=100;next.checksum = cfg_checksum(&next);
  if (!cfg_valid(next)) return false;
  target = next;
  return true;
}
// v5 mantiene el mismo tamano; el campo antes reservado pasa a escala/100.
static bool cfg_migrate_v5(const PersistCfgV7 &previous, PersistCfg &target) {
  if(previous.magic0!=CFG_MAGIC0 || previous.magic1!=CFG_MAGIC1 || previous.version!=5 ||
     previous.reservedFae>999 || previous.checksum!=xor_bytes((const uint8_t*)&previous,sizeof(previous)-1))return false;
  PersistCfg next={};next.mseAddr=0x13;memcpy(&next,&previous,offsetof(PersistCfgV7,checksum));next.fanCount=1;next.fan2Scale=6000;next.version=CFG_VERSION;next.reservedFae=(25U<<8)|60U;
  if(!JbcAddresses::valid(next.faeAddr) || next.faeAddr==next.mseAddr) next.faeAddr=FAE_ADDR_DEFAULT;
  next.vacuum=vacuumDefaults();next.pumpPower=100;next.checksum=cfg_checksum(&next);
  if(!cfg_valid(next))return false;
  target=next;return true;
}
static bool cfg_migrate_v6(const PersistCfgV7 &previous, PersistCfg &target) {
  if(previous.magic0!=CFG_MAGIC0 || previous.magic1!=CFG_MAGIC1 || previous.version!=6 ||
     previous.reservedFae<1 || previous.reservedFae>250 || previous.checksum!=xor_bytes((const uint8_t*)&previous,sizeof(previous)-1))return false;
  PersistCfg next={};next.mseAddr=0x13;memcpy(&next,&previous,offsetof(PersistCfgV7,checksum));next.fanCount=1;next.fan2Scale=6000;next.version=CFG_VERSION;
  next.reservedFae=(25U<<8)|(previous.reservedFae<10?10:previous.reservedFae);
  if(!JbcAddresses::valid(next.faeAddr) || next.faeAddr==next.mseAddr) next.faeAddr=FAE_ADDR_DEFAULT;
  next.vacuum=vacuumDefaults();next.pumpPower=100;next.checksum=cfg_checksum(&next);if(!cfg_valid(next))return false;
  target=next;return true;
}
static bool cfg_migrate_v7(const PersistCfgV7 &previous,PersistCfg &target) {
  if(previous.magic0!=CFG_MAGIC0 || previous.magic1!=CFG_MAGIC1 || previous.version!=7 ||
     previous.checksum!=xor_bytes((const uint8_t*)&previous,sizeof(previous)-1))return false;
  PersistCfg next={};next.mseAddr=0x13;memcpy(&next,&previous,offsetof(PersistCfgV7,checksum));
  next.version=CFG_VERSION;next.fanCount=1;next.fan2Scale=6000;if(!JbcAddresses::valid(next.faeAddr) || next.faeAddr==next.mseAddr) next.faeAddr=FAE_ADDR_DEFAULT;
  next.vacuum=vacuumDefaults();next.pumpPower=100;next.checksum=cfg_checksum(&next);
  if(!cfg_valid(next))return false;target=next;return true;
}
// v8 conserva ventiladores, escalas y frecuencia; MSE era fijo en 13.
static bool cfg_migrate_v8(const PersistCfgV8 &previous, PersistCfg &target) {
  if(previous.magic0!=CFG_MAGIC0 || previous.magic1!=CFG_MAGIC1 || previous.version!=8 ||
     previous.checksum!=xor_bytes((const uint8_t*)&previous,sizeof(previous)-1)) return false;
  PersistCfg next={};
  memcpy(&next,&previous,offsetof(PersistCfgV8,checksum));
  next.mseAddr=0x13; next.version=CFG_VERSION;
  if(!JbcAddresses::valid(next.faeAddr) || next.faeAddr==next.mseAddr) next.faeAddr=FAE_ADDR_DEFAULT;
  next.vacuum=vacuumDefaults();next.pumpPower=100;next.checksum=cfg_checksum(&next);
  if(!cfg_valid(next)) return false;
  target=next; return true;
}
// v9: conservar el par confirmado y todos los ajustes existentes.
static bool cfg_migrate_v9(const PersistCfgV9 &previous, PersistCfg &target) {
  if(previous.magic0!=CFG_MAGIC0 || previous.magic1!=CFG_MAGIC1 || previous.version!=9 ||
     previous.checksum!=xor_bytes((const uint8_t*)&previous,sizeof(previous)-1)) return false;
  PersistCfg next={};memcpy(&next,&previous,offsetof(PersistCfgV9,checksum));
  next.version=CFG_VERSION;next.vacuum=vacuumDefaults();next.pumpPower=100;next.checksum=cfg_checksum(&next);
  if(!cfg_valid(next))return false;target=next;return true;
}
// v10 conserva calibracion, direcciones y ajustes; inicia como MSE electrico.
static bool cfg_migrate_v10(const PersistCfgV10 &previous, PersistCfg &target) {
  if(previous.magic0!=CFG_MAGIC0 || previous.magic1!=CFG_MAGIC1 || previous.version!=10 ||
     previous.checksum!=xor_bytes((const uint8_t*)&previous,sizeof(previous)-1)) return false;
  PersistCfg next={};memcpy(&next,&previous,offsetof(PersistCfgV10,checksum));
  next.version=CFG_VERSION;next.suctionMode=SUCTION_MSE;next.pumpPower=100;next.checksum=cfg_checksum(&next);
  if(!cfg_valid(next))return false;target=next;return true;
}
static bool cfg_migrate_v11(const PersistCfgV11 &previous,PersistCfg &target) {
  if(previous.magic0!=CFG_MAGIC0 || previous.magic1!=CFG_MAGIC1 || previous.version!=11 ||
     previous.checksum!=xor_bytes((const uint8_t*)&previous,sizeof(previous)-1))return false;
  PersistCfg next={};memcpy(&next,&previous,offsetof(PersistCfgV11,checksum));
  next.version=CFG_VERSION;next.pumpPower=100;next.checksum=cfg_checksum(&next);
  if(!cfg_valid(next))return false;target=next;return true;
}
// Establece los valores iniciales cuando no hay configuracion recuperable.
static void cfg_defaults() {
  memset(&cfg, 0, sizeof(cfg));
  cfg.magic0 = CFG_MAGIC0;
  cfg.magic1 = CFG_MAGIC1;
  cfg.version = CFG_VERSION;cfg.pumpPower=100;
  cfg.vacuum=vacuumDefaults();
  cfg.msePurgeMs = 300;cfg.fanCount=1;cfg.fan2Scale=6000;
  cfg.mseTriggerTimeoutMs = 400;
  cfg.delaySecWorkFae = 10;
  cfg.reservedFae = (25U<<8)|60U;
  cfg.faeAddr = FAE_ADDR_DEFAULT;
  cfg.mseAddr = 0x13;
  cfg.faeAddrLocked = 1;
  cfg.faeSuctionLevel = 3;
  cfg.faeSelectFlow = 100;
}
// Aplica el snapshot EEPROM a las variables de trabajo, sin habilitar salidas.
static void cfg_apply() {
  g_pump_power=cfg.pumpPower;
  g_suction_mode=cfg.suctionMode;
  g_suction_identity_mode=cfg.suctionMode; // cfg_apply solo se ejecuta al cargar EEPROM.
  vacuum_sensor.configure(cfg.vacuum);
  g_mse_purge_ms = cfg.msePurgeMs;
  g_mse_trigger_timeout_ms = cfg.mseTriggerTimeoutMs;
  g_fan_rpm_scale = (cfg.reservedFae & 255) * 100;
  fan_count_apply(cfg.fanCount);g_fan2_scale=cfg.fan2Scale;
  fan_frequency_apply((cfg.reservedFae >> 8) * 1000U);
  st.delaySec[WORK_IDX] = g_mse_purge_ms / 1000.0f;
  fae.delaySecWork = cfg.delaySecWorkFae;
  fae.suctionLevel = cfg.faeSuctionLevel;
  fae.selectFlow = fae_custom_flow_clamp(cfg.faeSelectFlow);
  if (fae.selectFlow != cfg.faeSelectFlow) {
    cfg_dirty = true;
    cfg_save_deadline = millis() + CFG_SAVE_DEBOUNCE_MS;
  }
  jbc_addresses.begin(cfg.mseAddr,cfg.faeAddr);
  ADDR_MSE = jbc_addresses.mse;
  fae.addr = jbc_addresses.fae;
  fae.addr_locked = true;
  g_filter_sat = cfg.simAlarm == SIM_WARN;
  g_clogged = cfg.simAlarm == SIM_CRIT;
}
// Captura los ajustes actuales; programa escritura diferida y conserva offsets.
static void persist_save_cfg() {
  cfg.pumpPower=g_pump_power;
  cfg.suctionMode=g_suction_mode;
  cfg.vacuum=vacuum_sensor.calibration();
  cfg.msePurgeMs = g_mse_purge_ms;cfg.fanCount=g_fan_count;cfg.fan2Scale=g_fan2_scale;
  cfg.mseTriggerTimeoutMs = g_mse_trigger_timeout_ms;
  cfg.delaySecWorkFae = fae.delaySecWork;
  cfg.reservedFae = ((g_fan_pwm_hz/1000U)<<8)|(g_fan_rpm_scale/100U);
  cfg.faeSuctionLevel = fae.suctionLevel;
  cfg.faeSelectFlow = fae.selectFlow;
  // Las direcciones se copian SOLO en addresses_task al confirmar ambos roles.
  // Guardar otro ajuste durante descubrimiento no consolida un par incompleto.
  cfg.faeAddrLocked = 1;
  cfg.checksum = cfg_checksum(&cfg);
  cfg_write_snapshot = cfg;
  cfg_write_revision = cfg_revision;
  cfg_write_index = 0;
  cfg_writing = true;
}
// Carga v11 o migra v2..v10: conserva ajustes y parte de un ventilador.
static void persist_load_cfg() {
  PersistCfg stored;
  EEPROM.get(EEPROM_ADDR_CFG, stored);
  if (cfg_valid(stored)) {
    cfg = stored;
  } else {
    PersistCfgV2 previous;
    EEPROM.get(EEPROM_ADDR_CFG, previous);
    cfg_defaults();
    PersistCfgV3 previous3;
    EEPROM.get(EEPROM_ADDR_CFG, previous3);
    PersistCfgV4 previous4;
    EEPROM.get(EEPROM_ADDR_CFG, previous4);
    PersistCfgV11 previous11;EEPROM.get(EEPROM_ADDR_CFG,previous11);
    PersistCfgV10 previous10;EEPROM.get(EEPROM_ADDR_CFG,previous10);
    PersistCfgV9 previous9;EEPROM.get(EEPROM_ADDR_CFG,previous9);
    PersistCfgV8 previous8;EEPROM.get(EEPROM_ADDR_CFG,previous8);
    PersistCfgV7 previous7;EEPROM.get(EEPROM_ADDR_CFG,previous7);
    if (cfg_migrate_v11(previous11,cfg) || cfg_migrate_v10(previous10,cfg) || cfg_migrate_v9(previous9,cfg) || cfg_migrate_v8(previous8,cfg) || cfg_migrate_v7(previous7,cfg) || cfg_migrate_v6(previous7, cfg) || cfg_migrate_v5(previous7, cfg) || cfg_migrate_v4(previous4, cfg)) {
      // Valores previos conservados; se escribira el layout v11.
    } else if (previous3.magic0 == CFG_MAGIC0 && previous3.magic1 == CFG_MAGIC1 &&
        previous3.version == 3 &&
        previous3.checksum == xor_bytes((const uint8_t *)&previous3, sizeof(previous3) - 1) &&
        previous3.msePurgeMs <= 300000UL && previous3.msePurgeMs % 100UL == 0 &&
        previous3.delaySecWorkFae <= 300 && previous3.faeSuctionLevel <= 3 &&
        previous3.faeSelectFlow <= 1000 && previous3.simAlarm <= 2) {
      cfg.simAlarm = previous3.simAlarm;
      cfg.msePurgeMs = previous3.msePurgeMs;
      cfg.delaySecWorkFae = previous3.delaySecWorkFae;

      cfg.reservedFae = (25U<<8)|60U;
      cfg.faeAddr = previous3.faeAddr;
      cfg.faeAddrLocked = previous3.faeAddrLocked;
      cfg.faeSuctionLevel = previous3.faeSuctionLevel;
      cfg.faeSelectFlow = previous3.faeSelectFlow;
    } else if (previous.magic0 == CFG_MAGIC0 && previous.magic1 == CFG_MAGIC1 &&
               previous.version == 2 &&
               previous.checksum == xor_bytes((const uint8_t *)&previous, sizeof(previous) - 1)) {
      cfg.simAlarm = previous.simAlarm <= 2 ? previous.simAlarm : 0;
      cfg.delaySecWorkFae = previous.delaySecWorkFae <= 300 ? previous.delaySecWorkFae : 300;
      cfg.reservedFae = (25U<<8)|60U;
      cfg.faeAddr = previous.faeAddr;
      cfg.faeAddrLocked = previous.faeAddrLocked ? 1 : 0;
    }
    cfg_dirty = true;
    cfg_save_deadline = millis() + CFG_SAVE_DEBOUNCE_MS;
  }
  if(!JbcAddresses::valid(cfg.mseAddr)) cfg.mseAddr=0x13;
  if(!JbcAddresses::valid(cfg.faeAddr) || cfg.faeAddr==cfg.mseAddr) cfg.faeAddr=FAE_ADDR_DEFAULT;
  cfg_apply();
}
// Agrupa cambios de ajustes con debounce de 1500 ms.
static void schedule_cfg_save() {
  cfg_revision = (cfg_revision + 1) & 0x7FFF;
  cfg_dirty = true;
  cfg_save_deadline = millis() + CFG_SAVE_DEBOUNCE_MS;
}

// La confirmacion en RAM y la verificacion EEPROM son eventos distintos.
static bool addr_announced=false,addr_wait_save=false;
static uint8_t addr_notice_mse=0,addr_notice_fae=0;
static void addresses_task() {
  if(jbc_addresses.confirmed!=3) {
    addr_announced=false; addr_wait_save=false; return;
  }
  if(jbc_addresses.confirmed==3 && (cfg.mseAddr!=ADDR_MSE || cfg.faeAddr!=fae.addr)) {
    cfg.mseAddr=ADDR_MSE; cfg.faeAddr=fae.addr; cfg.faeAddrLocked=1;
    schedule_cfg_save();
  }
  if(addr_announced && addr_notice_mse==ADDR_MSE && addr_notice_fae==fae.addr) return;
  addr_announced=true; addr_notice_mse=ADDR_MSE; addr_notice_fae=fae.addr;
  console_events.push(CE_ADDR_CONFIRM,ADDR_MSE,fae.addr);
  PersistCfg saved;
  EEPROM.get(EEPROM_ADDR_CFG,saved);
  if(cfg_valid(saved) && saved.mseAddr==ADDR_MSE && saved.faeAddr==fae.addr) {
    console_events.push(CE_ADDR_EXISTING,ADDR_MSE,fae.addr);
    addr_wait_save=false;
  } else addr_wait_save=true;
}
// AA64 v1: revision Arduino y fecha de este firmware, solo hacia LCD.
static void firmware_info_lcd_task() {
  static uint32_t last=0;
  const uint32_t now=millis();
  if((uint32_t)(now-last)<1000UL || Serial3.availableForWrite()<16) return;
  uint8_t p[16];FirmwareInfo::encode(p);Serial3.write(p,sizeof(p));last=now;
}

// AA62 v1: direcciones reales y mascaras de descubrimiento, cada segundo.
static void addresses_lcd_task() {
  static uint32_t last=0;
  const uint32_t now=millis();
  if((uint32_t)(now-last)<250UL || Serial3.availableForWrite()<16) return;
  uint8_t p[16]={0xAA,0x62,1,ADDR_MSE,fae.addr,jbc_addresses.claimed,jbc_addresses.confirmed,
    1,g_suction_mode,g_suction_identity_mode,g_pump_power,1,local_control.mask,1,local_control.seq}; // 12=manual mask,13=capability,14=echo seq
  p[15]=xor_bytes(p,15); Serial3.write(p,sizeof(p)); last=now;
}

// Guarda la identidad FAE con su checksum en el bloque reservado.
static void persist_save_fae_devid() {
  PersistDevId b;
  b.magic0 = 'F';
  b.magic1 = 'D';
  memcpy(b.id, fae.dev_id, FAE_DEVID_LEN);
  b.checksum = xor_bytes((const uint8_t *)&b, sizeof(b) - 1);
  EEPROM.put(EEPROM_ADDR_FAEID, b);
#if DBG_SHOW_PROTO
  Serial.println(F("[CFG] FAE DeviceID guardada"));
#endif
}
// Recupera identidad valida o inicializa el valor de respaldo.
static void persist_load_fae_devid() {
  PersistDevId b;
  EEPROM.get(EEPROM_ADDR_FAEID, b);
  if (b.magic0 == 'F' && b.magic1 == 'D' &&
      b.checksum == xor_bytes((const uint8_t *)&b, sizeof(b) - 1)) {
    memcpy(fae.dev_id, b.id, FAE_DEVID_LEN);
  } else {

    memcpy(fae.dev_id, "849158E467A340159646170D6B1595EF", FAE_DEVID_LEN);
  }
}
// Escritura incremental de ajustes con comprobacion final y respuesta al LCD.
static void eeprom_task() {
  if (cfg_writing) {
    if (!eeprom_is_ready())
      return;
    if (cfg_write_index < sizeof(PersistCfg)) {

      const uint8_t *bytes = (const uint8_t *)&cfg_write_snapshot;
      EEPROM.update(EEPROM_ADDR_CFG + cfg_write_index, bytes[cfg_write_index]);
      ++cfg_write_index;
      return;
    }
    PersistCfg verify;
    EEPROM.get(EEPROM_ADDR_CFG, verify);
    cfg_write_ok = cfg_valid(verify) && memcmp(&verify, &cfg_write_snapshot, sizeof(verify)) == 0;
    cfg_writing = false;
    if(addr_wait_save && jbc_addresses.confirmed==3 &&
       cfg_write_snapshot.mseAddr==addr_notice_mse && cfg_write_snapshot.faeAddr==addr_notice_fae) {
      console_events.push(cfg_write_ok?CE_ADDR_SAVED:CE_ADDR_FAILED,addr_notice_mse,addr_notice_fae);
      addr_wait_save=false;
    }
    if (lcd_save_pending && (cfg_write_revision == lcd_save_revision ||
                             (cfg_write_revision == cfg_revision && !cfg_dirty))) {
      lcd_config_saved_done = true;
    }
    return;
  }
  if (cfg_dirty && (int32_t)(millis() - cfg_save_deadline) >= 0) {
    cfg_dirty = false;
    persist_save_cfg();
  }
}

static uint8_t lcd_cfg_tx[36],lcd_cfg_extra[16],lcd_cfg_vac[16];
static bool lcd_cfg_vac_pending=false;
static bool lcd_cfg_extra_pending=false;
static bool lcd_cfg_tx_pending = false;
// Lee un entero little-endian del protocolo de configuracion LCD.
// ============================================================================
// LCD: recepcion y respuesta de configuracion AA59.
// ============================================================================
static uint16_t cfg_u16(const uint8_t *p) {
  return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}
// Escribe un entero little-endian de 16 bits en un paquete LCD.
static void cfg_put16(uint8_t *p, uint16_t value) {
  p[0] = value;
  p[1] = value >> 8;
}
// Escribe un entero little-endian de 32 bits en un paquete LCD.
static void cfg_put32(uint8_t *p, uint32_t value) {
  for (uint8_t i = 0; i < 4; ++i)
    p[i] = value >> (8 * i);
}
// Publica AA59 con ajustes, revision y resultado; campos reservados permanecen fijos.
static void lcd_cfg_reply(uint8_t type, uint8_t seq, uint8_t status) {
  memset(lcd_cfg_tx, 0, sizeof(lcd_cfg_tx));
  lcd_cfg_tx[0] = 0xAA;
  lcd_cfg_tx[1] = 0x59;
  lcd_cfg_tx[2] = type;
  lcd_cfg_tx[3] = seq;
  lcd_cfg_tx[4] = status;
  cfg_put16(lcd_cfg_tx + 5, g_mse_purge_ms / 100UL);
  cfg_put16(lcd_cfg_tx + 7, fae.delaySecWork);
  lcd_cfg_tx[9] = fae.suctionLevel;
  cfg_put16(lcd_cfg_tx + 10, fae.selectFlow);
  cfg_put16(lcd_cfg_tx + 12, cfg_revision);
  cfg_put16(lcd_cfg_tx + 14, g_mse_trigger_timeout_ms);
  cfg_put16(lcd_cfg_tx + 16, filter_state.carbonHours);
  cfg_put16(lcd_cfg_tx + 18, filter_state.filterHours);
  cfg_put16(lcd_cfg_tx + 20, fae.filterLife);
  cfg_put16(lcd_cfg_tx + 22, fae.filterSat);
  cfg_put32(lcd_cfg_tx + 24, filter_state.carbonSeconds);
  cfg_put32(lcd_cfg_tx + 28, filter_state.filterSeconds);
  lcd_cfg_tx[32] = fae_filter_flags();
  lcd_cfg_tx[33]=0xAB;lcd_cfg_tx[34]=1; // extension tipo actuador
  memset(lcd_cfg_extra,0,sizeof(lcd_cfg_extra));
  lcd_cfg_extra[0]=0xAA;lcd_cfg_extra[1]=0x61;lcd_cfg_extra[2]=1;lcd_cfg_extra[3]=seq;
  lcd_cfg_extra[4]=g_fan_count;cfg_put16(lcd_cfg_extra+5,g_fan_rpm_scale);
  cfg_put16(lcd_cfg_extra+7,g_fan2_scale);lcd_cfg_extra[9]=g_fan_pwm_hz/1000;
  lcd_cfg_extra[15]=xor_bytes(lcd_cfg_extra,15);lcd_cfg_extra_pending=true;
  memset(lcd_cfg_vac,0,sizeof(lcd_cfg_vac));
  lcd_cfg_vac[0]=0xAA;lcd_cfg_vac[1]=0x63;lcd_cfg_vac[2]=1;lcd_cfg_vac[3]=seq;
  const VacuumCalibration &vc=vacuum_sensor.calibration();
  cfg_put16(lcd_cfg_vac+4,vc.rangeKpa);cfg_put16(lcd_cfg_vac+6,vc.zeroMv);
  cfg_put16(lcd_cfg_vac+8,vc.fullMv);cfg_put16(lcd_cfg_vac+10,vc.referenceMv);
  lcd_cfg_vac[12]=g_suction_mode;lcd_cfg_vac[13]=2;lcd_cfg_vac[14]=g_pump_power;
  lcd_cfg_vac[15]=xor_bytes(lcd_cfg_vac,15);lcd_cfg_vac_pending=true;
  lcd_cfg_tx[35] = xor_bytes(lcd_cfg_tx, 35);
  lcd_cfg_tx_pending = true;
}
// Valida revision y rangos antes de guardar ajustes o restablecer filtros/contadores.
static void lcd_cfg_command(const uint8_t *p) {
  if(p[2]==9) {
    if(local_control.accept(p,millis())) {
      if(module_reconnect.blocksOutput())local_control.clear(1);
      relay_set(g_pump_requested);fae_task();counters_sync();
    }
    return;
  }
  if (p[2] == 7 || p[2] == 8) {
    counters_lcd_command(p);
    return;
  }
  if (p[2] == 1) {
    lcd_cfg_reply(3, p[3], 0);
    return;
  }
  if (p[2] != 2 && p[2] != 5 && p[2] != 6)
    return;
  if (lcd_save_pending) {
    lcd_cfg_reply(4, p[3], 3);
    return;
  }
  if (cfg_u16(p + 12) != cfg_revision) {
    lcd_cfg_reply(4, p[3], 2);
    return;
  }
  const bool powerExtension=p[33]==0xAB;
  const bool modeExtension=p[33]==0xAA || powerExtension;
  const uint8_t incomingFans=modeExtension?(p[34]&3):p[34];
  const uint8_t incomingMode=modeExtension?(p[34]>>2):g_suction_mode;
  const bool modeValid=incomingMode<=SUCTION_MVE && incomingFans>=1 && incomingFans<=2;
  if(modeExtension && !modeValid){lcd_cfg_reply(4,p[3],1);return;}
  const bool vacuumExtension=p[33]==0xA9 || modeExtension;
  const bool dualExtension=(p[33]==0xA8 || vacuumExtension) && incomingFans>=1 && incomingFans<=2;
  const bool frequencyExtension=p[34]>=0xD5 && p[34]<=0xDC && p[33]>=10 && p[33]<=250;
  const bool scaleExtension = p[33] == 0xA6 && p[34] >= 1 && p[34] <= 250;
  const bool watchdogExtension = (p[33] == 0xA5 && p[34] == 1) || scaleExtension || frequencyExtension || dualExtension;
  if ((!powerExtension && p[4]) || ((p[33] || p[34]) && !watchdogExtension)) {
    lcd_cfg_reply(4, p[3], 1);
    return;
  }
  if (p[2] == 2) {
    const uint16_t mse = cfg_u16(p + 5), work = cfg_u16(p + 7), flow = cfg_u16(p + 10);
    const uint16_t carbon = cfg_u16(p + 16), filter = cfg_u16(p + 18);
    // LCD anterior: campos reservados a cero, conservar el tiempo vigente.
    const uint16_t watchdog = watchdogExtension ? cfg_u16(p + 14) : g_mse_trigger_timeout_ms;
    if (mse > 3000 || work > 300 || p[9] > 3 || flow < 100 || flow > 1000 || carbon > 30000 ||
        filter > 30000 || watchdog < 100 || watchdog > 10000 || watchdog % 100 != 0) {
      lcd_cfg_reply(4, p[3], 1);
      return;
    }
    const uint16_t scale1=dualExtension?cfg_u16(p+20):g_fan_rpm_scale;
    const uint16_t scale2=dualExtension?cfg_u16(p+22):g_fan2_scale;
    const uint16_t frequency=dualExtension?cfg_u16(p+24):g_fan_pwm_hz;
    if(dualExtension && (scale1<1000 || scale1>25000 || scale1%100 || scale2<1000 ||
       scale2>25000 || scale2%100 || frequency<21000 || frequency>28000 || frequency%1000)) {
      lcd_cfg_reply(4,p[3],1);return;
    }
    VacuumCalibration vc=vacuum_sensor.calibration();
    if(vacuumExtension) {
      vc.rangeKpa=p[26];vc.zeroMv=cfg_u16(p+27);vc.fullMv=cfg_u16(p+29);vc.referenceMv=cfg_u16(p+31);
      if(!vacuumCalibrationValid(vc)){lcd_cfg_reply(4,p[3],1);return;}
    }
    const uint8_t power=powerExtension?p[4]:g_pump_power;
    if(power<50 || power>100 || power%5){lcd_cfg_reply(4,p[3],1);return;}
    // No cambiar el actuador fisico durante aspiracion, purga o salida forzada.
    if(module_reconnect.blocksOutput() &&
       ((modeExtension && incomingMode!=g_suction_mode) || power!=g_pump_power)) {
      lcd_cfg_reply(4,p[3],3);return;
    }
    if(((modeExtension && incomingMode!=g_suction_mode) || power!=g_pump_power) &&
       (g_trg_state!=TRG_IDLE || g_suction_on ||
        g_pump_on)) {
      lcd_cfg_reply(4,p[3],3);return;
    }
    g_pump_power=power;
    if(modeExtension)g_suction_mode=incomingMode;
    if(vacuumExtension && memcmp(&vc,&cfg.vacuum,sizeof(vc))) vacuum_sensor.configure(vc);
    if(dualExtension){fan_count_apply(incomingFans);g_fan_rpm_scale=scale1;g_fan2_scale=scale2;fan_frequency_apply(frequency);}
    g_mse_purge_ms = (uint32_t)mse * 100UL;
    g_mse_trigger_timeout_ms = watchdog;
    if(frequencyExtension) {
      g_fan_rpm_scale=(uint16_t)p[33]*100;
      fan_frequency_apply((uint16_t)(p[34]&0x3F)*1000);
    } else if(scaleExtension)g_fan_rpm_scale=(uint16_t)(p[34]<10?10:p[34])*100;
    st.delaySec[WORK_IDX] = g_mse_purge_ms / 1000.0f;
    fae.delaySecWork = work;
    fae.suctionLevel = p[9];
    fae.selectFlow = flow;
    fae_filter_set_hours(carbon, filter);

    fae_filter_changed();
  } else if (p[2] == 5)
    fae_filter_reset_carbon();
  else
    fae_filter_replace_filter();
  lcd_save_seq = p[3];
  lcd_save_revision = cfg_revision;
  lcd_filter_target = filter_revision;
  lcd_config_saved_done = false;
  lcd_save_pending = true;
}
// Recibe ajustes AA59 y encola respuestas completas sin alterar la telemetria.
static void lcd_cfg_task() {
  static uint8_t rx[36], count = 0;
  static uint32_t last_byte_ms = 0;
  const uint32_t now = millis();
  if (count && (uint32_t)(now - last_byte_ms) > 100UL)
    count = 0;
  if (lcd_save_pending && lcd_config_saved_done &&
      (filter_write_failed || filter_saved_revision == lcd_filter_target ||
       (filter_saved_revision == filter_revision && filter_revision != lcd_filter_target))) {
    if (filter_write_failed)
      cfg_write_ok = false;
    lcd_save_pending = false;
    lcd_save_result = true;
  }
  if (lcd_save_result && !lcd_cfg_tx_pending) {
    lcd_save_result = false;
    lcd_cfg_reply(4, lcd_save_seq, !cfg_write_ok ? 4 : (lcd_save_revision == cfg_revision ? 0 : 2));
  }

  if (lcd_cfg_tx_pending) {
    if (Serial3.availableForWrite() >= (int)sizeof(lcd_cfg_tx)) {
      Serial3.write(lcd_cfg_tx, sizeof(lcd_cfg_tx));
      lcd_cfg_tx_pending = false;
    }
    return;
  }
  if(lcd_cfg_extra_pending) {
    if(Serial3.availableForWrite()>=(int)sizeof(lcd_cfg_extra)) {
      Serial3.write(lcd_cfg_extra,sizeof(lcd_cfg_extra));lcd_cfg_extra_pending=false;
    }
    return;
  }
  if(lcd_cfg_vac_pending) {
    if(Serial3.availableForWrite()>=(int)sizeof(lcd_cfg_vac)) {
      Serial3.write(lcd_cfg_vac,sizeof(lcd_cfg_vac));lcd_cfg_vac_pending=false;
    }
    return;
  }
  uint8_t budget = 32;
  while (budget-- && Serial3.available()) {
    const uint8_t by = Serial3.read();
    last_byte_ms = millis();
    if (count == 0) {
      if (by == 0xAA)
        rx[count++] = by;
    } else if (count == 1) {
      if (by == 0x59)
        rx[count++] = by;
      else
        count = by == 0xAA ? 1 : 0;
    } else {
      rx[count++] = by;
      if (count == sizeof(rx)) {
        count = 0;
        if (xor_bytes(rx, 35) == rx[35]) {
          lcd_cfg_command(rx);
          if (lcd_cfg_tx_pending)
            return;
        }
      }
    }
  }
}

// Consola a 115200: ayuda/ensayo por partes y comandos antiguos compatibles.
// ============================================================================
// CONSOLA USB: entrada acotada, comandos, seguimiento y ensayo.
// ============================================================================
#include "ConsoleLine.h"
#include "ConsoleUI.h"
static ConsoleLine g_console_line;

// Resumen de estado MSE, FAE y enlace para diagnostico manual.
static void cli_print_status() {
  Serial.print(F("[MSE] addr=0x"));
  Serial.print(ADDR_MSE, HEX);
  Serial.print(F(" vac="));
  Serial.print(g_vacuum_level);
  Serial.print(F("% suc="));
  Serial.print(g_suction_on ? 1 : 0);
  Serial.print(F(" clog="));
  Serial.print(g_clogged ? 1 : 0);
  Serial.print(F(" fsat="));
  Serial.print(g_filter_sat ? 1 : 0);
  Serial.print(F(" leak="));
  Serial.print(g_leakage ? 1 : 0);
  Serial.print(F(" ppurge="));
  Serial.print(st.delaySec[WORK_IDX]);
  Serial.println(F("s"));
  Serial.print(F("[FAE] addr=0x"));
  Serial.print(fae.addr, HEX);
  Serial.print(F(" lock="));
  Serial.print(fae.addr_locked ? 1 : 0);
  Serial.print(F(" work="));
  Serial.print(fae.intakeWork ? 1 : 0);
  Serial.print(F(" cont="));
  Serial.print(fae.continuous ? 1 : 0);
  Serial.print(F(" afterrun="));
  Serial.print(fae.delaySecWork);
  Serial.print(F("s err=0x"));
  Serial.println(fae.statError, HEX);
  Serial.print(F("[FAE CFG] programRaw="));
  Serial.print(fae.suctionLevel);
  Serial.print(F(" customFlow="));
  Serial.print(fae.selectFlow);
  Serial.print(F(" lcdPct="));
  Serial.println(fae_setpoint_percent());
  Serial.print(F("[LINK] "));
  Serial.println(g_link_up ? F("UP") : F("DOWN"));
}

// vacdiag solo observa: no calibra, no guarda EEPROM y no activa salidas.
static bool vac_diag_pending = false;
static void vacuum_diag_task() {
  if (!vac_diag_pending || ui_busy() || JbcUart.available()) return;
  const uint32_t now = millis();
  const uint16_t pressure = vacuum_sensor.vacuumDeciKpa(now);
  const int n = snprintf_P(ui_text, sizeof(ui_text),
      PSTR("[VAC] ADC=%u raw=%umV filt=%umV vac=%u%% p=-%u.%ukPa ok=%u err=%s age=%lums\r\n"),
      vacuum_sensor.adc(), vacuum_sensor.rawMv(), vacuum_sensor.filteredMv(),
      vacuum_sensor.percent(now), pressure / 10U, pressure % 10U,
      vacuum_sensor.valid(now) ? 1 : 0, vacuum_sensor.error(now),
      (unsigned long)vacuum_sensor.age(now));
  if (n > 0 && n < (int)sizeof(ui_text)) { ui_len = (uint8_t)n; ui_pos = 0; }
  vac_diag_pending = false;
}

// Instantanea consultada con gatillodiag; una linea acotada por pasada.
static void trigger_diag_request() {
  trigger_report_on=trigger_on_count;trigger_report_off=trigger_off_count;
  trigger_report_other=trigger_other_count;
  trigger_report_age=trigger_seen?(uint32_t)(millis()-trigger_last_ms):0;
  trigger_report_len=trigger_last_len;trigger_report_v=trigger_last_v;
  trigger_report_second=trigger_last_second;
  trigger_report_timeout=g_mse_trigger_timeout_ms;trigger_report_line=0;
}
static void trigger_diag_task() {
  if(trigger_report_line>=3 || JbcUart.available())return;
  char line[64];int n;
  if(trigger_report_line==0)
    n=snprintf(line,sizeof(line),"[GATILLO] on=%lu off=%lu\r\n",
       (unsigned long)trigger_report_on,(unsigned long)trigger_report_off);
  else if(trigger_report_line==1)
    n=snprintf(line,sizeof(line),"[GATILLO] other=%lu len=%u b0=%u b1=%u\r\n",
       (unsigned long)trigger_report_other,(unsigned)trigger_report_len,
       (unsigned)trigger_report_v,(unsigned)trigger_report_second);
  else
    n=snprintf(line,sizeof(line),"[GATILLO] ageMs=%lu timeoutMs=%u\r\n",
       (unsigned long)trigger_report_age,(unsigned)trigger_report_timeout);
  if(n<=0 || n>=(int)sizeof(line)){trigger_report_line=3;return;}
  if(Serial.availableForWrite()<n)return;
  Serial.write((const uint8_t*)line,n);++trigger_report_line;
}

// Temporary redetection trial. Uses the selected and already saved mode.
static void reconnect_task() {
  if(module_reconnect.tick(millis())) {
    g_suction_identity_mode=module_reconnect.target;
    g_mse_last_rx_ms=0;
    jbc_addresses.claimed &= (uint8_t)~1;
    jbc_addresses.confirmed &= (uint8_t)~1;
  }
  if(module_reconnect.blocksOutput()) {
    local_control.clear(1);g_trg_state=TRG_IDLE;g_suction_on=false;
    g_relay_off_deadline=0;relay_set(false);
  }
}
static bool reconnect_command(const char *cmd) {
  if(strcmp(cmd,"reconectar") && strncmp(cmd,"reconectar ",11))return false;
  if(!strcmp(cmd,"reconectar estado")){module_reconnect.reportLine=0;return true;}
  unsigned seconds=10;
  if(cmd[10]) {
    const char *q=cmd+11;seconds=0;
    if(!*q){ui_help=PSTR("[RED] Uso: reconectar 5..60 | reconectar estado\r\n");return true;}
    while(*q) {
      if(*q<'0' || *q>'9' || seconds>60){seconds=0;break;}
      seconds=seconds*10+(*q++-'0');
    }
  }
  if(seconds<5 || seconds>60){ui_help=PSTR("[RED] Uso: reconectar 5..60 | reconectar estado\r\n");return true;}
  if(module_reconnect.silent() || g_trg_state!=TRG_IDLE || g_suction_on ||
     g_pump_on || g_pump_requested || (local_control.mask&1) ||
     cfg_dirty || cfg_writing || !cfg_write_ok || lcd_save_pending || cfg.suctionMode!=g_suction_mode) {
    ui_help=PSTR("[RED] Ocupado: parar succion y guardar el modo primero.\r\n");return true;
  }
  module_reconnect.start(millis(),(uint8_t)seconds,g_suction_mode);
  local_control.clear(1);g_mse_last_rx_ms=0;
  jbc_addresses.claimed &= (uint8_t)~1;
  jbc_addresses.confirmed &= (uint8_t)~1;
  relay_set(false);
  return true;
}
// Short deferred lines: no printing from RX and no Serial blocking waits.
static void reconnect_report_task() {
  if(module_reconnect.reportLine>=3 || ui_busy())return;
  char line[64];int n;
  if(module_reconnect.reportLine==0)
    n=snprintf_P(line,sizeof(line),PSTR("[RED] fase=%u modo=%u identidad=%u\r\n"),
      module_reconnect.phase,g_suction_mode,g_suction_identity_mode);
  else if(module_reconnect.reportLine==1)
    n=snprintf_P(line,sizeof(line),PSTR("[RED] ignoradas=%u HS=%u FW=%u ID=%u ONbloq=%u\r\n"),
      module_reconnect.ignored,module_reconnect.hs,module_reconnect.fw,
      module_reconnect.id,module_reconnect.blockedOn);
  else
    n=snprintf_P(line,sizeof(line),PSTR("[RED] FAE=%u; fases 1:silencio 2:ID 3:OFF 4:listo\r\n"),module_reconnect.faeFrames);
  if(n<=0 || n>=(int)sizeof(line)){++module_reconnect.reportLine;return;}
  if(Serial.availableForWrite()<n)return;
  Serial.write((const uint8_t*)line,n);++module_reconnect.reportLine;
}

// Despacha comandos de consola. Los comandos existentes conservan sus efectos.
static void cli_exec(const char *cmd) {
  if(reconnect_command(cmd))return;
  if (!strcmp(cmd, "vacdiag")) { vac_diag_pending = true; return; }
  if (!strcmp(cmd, "gatillodiag")) { trigger_diag_request(); return; }
  if (!strcmp(cmd, "uart")) { jbc_diag_request(); return; }
  if (!strcmp(cmd, "version")) {
    Serial.println(F("[VERSION] Arduino " EMULATOR_VERSION " | arranque no bloqueante | LCD Serial3 | RES D3"));
    return;
  }
  if (ui_command(cmd))
    return;
  if (!strcmp(cmd, "estado"))
    cmd = "status";

  if (!strcmp(cmd, "scan")) {
    const uint32_t ahora = millis();
    Serial.println(F("\n====== MONITOR DE SALUD DEL BUS MULTIPUNTO ======"));

    Serial.print(F(" Desoldador MSE [0x")); Serial.print(ADDR_MSE,HEX); Serial.print(F("]: "));
    bool mse_vivo = g_link_up && (ahora - g_mse_last_rx_ms < LINK_TIMEOUT_MS);
    if (mse_vivo) {
      Serial.print(F("🟢 ONLINE  | Activo hace: "));
      Serial.print(ahora - g_mse_last_rx_ms);
      Serial.println(F(" ms"));
    } else {
      Serial.println(F("🔴 OFFLINE / DISCONNECTED"));
    }

    Serial.print(F(" Extractor FAE  [0x")); Serial.print(fae.addr,HEX); Serial.print(F("]: "));
    bool fae_vivo = g_link_up && (ahora - g_fae_last_rx_ms < LINK_TIMEOUT_MS);
    if (fae_vivo) {
      Serial.print(F("🟢 ONLINE  | Activo hace: "));
      Serial.print(ahora - g_fae_last_rx_ms);
      Serial.println(F(" ms"));
    } else {
      Serial.println(F("🔴 OFFLINE / DISCONNECTED"));
    }

    Serial.print(F(" Capa de Enlace P02   : "));
    if (g_base_state == BASE_P02_ACTIVE)
      Serial.println(F("🔒 MODO BINARIO ACTIVO (8E1)"));
    else
      Serial.println(F("🔓 EN FASE BASE/HANDSHAKE"));
    Serial.println(F("================================================="));
    return;
  }

  if (counters_cli(cmd))
    return;
  if (!strcmp(cmd, "fanstatus")) {
    fan_print_status();
  } else if (!strncmp(cmd, "fanpwm ", 7)) {
    fan_pwm_command(cmd + 7);
  } else if (!strncmp(cmd, "alerttest ", 10)) {
    alerts_demo_command(cmd + 10);
  } else if (!strcmp(cmd, "alerts")) {
    Serial.print(F("[ALERTS] MSE="));
    Serial.print(lcd_mse_alerts);
    Serial.print(F(" FAE="));
    Serial.print(lcd_fae_alerts);
    Serial.print(F(" BUS="));
    Serial.print(lcd_bus_alerts);
    Serial.print(F(" BCC="));
    Serial.println(alert_bcc_count);
  } else if (!strcmp(cmd, "critico")) {
    cfg.simAlarm = SIM_CRIT;
    g_clogged = true;
    g_filter_sat = false;
    schedule_cfg_save();
    Serial.println(F("[CLI] CRITICO (CLOGGED 92%/err4)"));
  } else if (!strcmp(cmd, "warn")) {
    cfg.simAlarm = SIM_WARN;
    g_clogged = false;
    g_filter_sat = true;
    schedule_cfg_save();
    Serial.println(F("[CLI] WARN (FILTER_SAT 78%/err8)"));
  } else if (!strcmp(cmd, "clear")) {
    cfg.simAlarm = SIM_NONE;
    g_clogged = false;
    g_filter_sat = false;
    schedule_cfg_save();
    Serial.println(F("[CLI] alarmas limpiadas"));
  } else if (!strncmp(cmd, "delay ", 6)) {
    char *end;
    const double seconds = strtod(cmd + 6, &end);
    if (end == cmd + 6 || *end != '\0' || !(seconds >= 0 && seconds <= 300)) {
      Serial.println(F("[CLI] delay: usar 0..300 segundos"));
      return;
    }
    g_mse_purge_ms = (uint32_t)(seconds * 10.0 + 0.5) * 100UL;
    st.delaySec[WORK_IDX] = g_mse_purge_ms / 1000.0f;
    schedule_cfg_save();
    Serial.print(F("[CLI] post-purga MSE="));
    Serial.print(st.delaySec[WORK_IDX], 1);
    Serial.println(F("s"));
  } else if (!strncmp(cmd, "faedelay ", 9)) {
    uint16_t v = (uint16_t)atoi(cmd + 9);
    if (v > 300)
      v = 300;
    fae.delaySecWork = v;
    schedule_cfg_save();
    Serial.print(F("[CLI] after-run FAE="));
    Serial.print(v);
    Serial.println(F("s"));
  } else if (!strncmp(cmd, "faeaddr ", 8)) {
    const long a = strtol(cmd+8,nullptr,10);
    if(a<0x10 || a>0x1F || a==ADDR_MSE) {
      Serial.println(F("[ADDR] Usar 16..31, distinta de MSE")); return;
    }
    local_control.clear(1);
    relay_set(false); g_trg_state=TRG_IDLE; g_suction_on=false;
    fae_work_reset(); fan_set_enabled(false);
    jbc_addresses.begin(ADDR_MSE,(uint8_t)a); fae.addr=(uint8_t)a;
    g_mse_last_rx_ms=g_fae_last_rx_ms=0; g_link_up=false;
    Serial.println(F("[ADDR] Preferencia temporal; confirmar ambos en estacion"));
  } else if (!strcmp(cmd,"addr auto")) {
    local_control.clear(1);
    relay_set(false); g_trg_state=TRG_IDLE; g_suction_on=false;
    fae_work_reset(); fan_set_enabled(false);
    jbc_addresses.begin(ADDR_MSE,fae.addr);
    g_mse_last_rx_ms=g_fae_last_rx_ms=0; g_link_up=false;
    Serial.println(F("[ADDR] Redescubrimiento listo; reiniciar estacion"));
  } else if (!strcmp(cmd,"addr show")) {
    ui_len=(uint8_t)snprintf(ui_text,sizeof(ui_text),
      "[ADDR] MSE=0x%02X FAE=0x%02X presentados=%u confirmados=%u\r\n",
      ADDR_MSE,fae.addr,jbc_addresses.claimed,jbc_addresses.confirmed);
    ui_pos=0;
  } else if (!strcmp(cmd, "faeon") || !strcmp(cmd, "fae work on")) {
    fae_work_set(true);
    Serial.println(F("[FAE] Trabajo ON"));
  } else if (!strcmp(cmd, "faeoff") || !strcmp(cmd, "fae work off")) {
    fae_work_set(false);
    Serial.println(F("[FAE] Trabajo OFF con retardo"));
  } else if (!strcmp(cmd, "fae stop")) {
    fae_work_reset();
    Serial.println(F("[FAE] Trabajo parado sin retardo"));
  } else if (!strcmp(cmd, "status") || !strcmp(cmd, "?")) {
    cli_print_status();
  }

  else if (!strncmp(cmd, "clogmse ", 8)) {
    uint16_t pct = (uint16_t)atoi(cmd + 8);
    if (pct > 100)
      pct = 100;

    if (pct >= 92) {
      g_clogged = true;
      g_filter_sat = false;
    } else if (pct >= 70) {
      g_clogged = false;
      g_filter_sat = true;
    } else {
      g_clogged = false;
      g_filter_sat = false;
    }

    cfg.simAlarm = (g_clogged ? SIM_CRIT : (g_filter_sat ? SIM_WARN : SIM_NONE));
    schedule_cfg_save();

    Serial.print(F("[CLI] Filtro Desoldador MSE [0x")); Serial.print(ADDR_MSE,HEX); Serial.print(F("] fijado al "));
    Serial.print(pct);
    Serial.println(F("%"));
    return;
  }

  else if (!strncmp(cmd, "clogfae ", 8)) {
    uint16_t pct = (uint16_t)atoi(cmd + 8);
    if (pct > 100)
      pct = 100;

    fae_filter_simulate_saturation(pct);

    Serial.print(F("[CLI] Filtro Extractor FAE [0x")); Serial.print(fae.addr,HEX); Serial.print(F("] fijado al "));
    Serial.print(pct);
    Serial.println(F("%"));
    return;
  } else if (cmd[0])
    Serial.println(F("[CLI] Comando desconocido. Escriba help."));

  return;
}

// Procesa hasta 24 caracteres y un comando por vuelta; descarta lineas desbordadas.
static void cli_task() {

  uint8_t budget = 24;
  while (budget-- && Serial.available()) {
    const ConsoleLine::Result result = g_console_line.feed((char)Serial.read());
    if (result == ConsoleLine::TOO_LONG) {
      ui_help = PSTR("[CLI] Linea descartada: maximo 63 caracteres.\r\n");
      return;
    }
    if (result == ConsoleLine::READY) {
      cli_exec(g_console_line.text);
      return;
    }
  }
}

// Metadatos congelados al watchdog y al terminar la ventana posterior.
struct TriggerCaptureMeta {
  uint32_t on,off,other,lastOn,lastOff,age,bcc,mseAge,faeAge;
  uint32_t onAfter,offAfter,otherAfter,bccAfter,endMs;
  uint16_t timeout;
  uint8_t state,address,seen;
  JbcRxStats uart,uartAfter;
};
static TriggerCaptureMeta trigger_capture;
static void trigger_capture_start(uint32_t now) {
  if(!trigger_trace.begin(now)) return; // Preserva el primer fallo pendiente.
  if(g_pay_len)suction_packets.record(now,g_pay,g_pay_len,SuctionPacketTrace::PK_PENDING,ADDR_MSE,module_reconnect.phase,g_trg_state);
  suction_packets.begin(now,trigger_trace.id);
  trigger_capture.on=trigger_on_count;trigger_capture.off=trigger_off_count;
  trigger_capture.other=trigger_other_count;
  trigger_capture.lastOn=trigger_trace.lastOn;trigger_capture.lastOff=trigger_trace.lastOff;
  trigger_capture.seen=(trigger_trace.onSeen?1:0)|(trigger_trace.offSeen?2:0);
  trigger_capture.age=(uint32_t)(now-g_trigger_watchdog_ms);
  trigger_capture.timeout=g_mse_trigger_timeout_ms;
  trigger_capture.state=g_trg_state;trigger_capture.address=ADDR_MSE;
  trigger_capture.bcc=console_bcc_total;
  trigger_capture.mseAge=(uint32_t)(now-g_mse_last_rx_ms);
  trigger_capture.faeAge=(uint32_t)(now-g_fae_last_rx_ms);
  trigger_capture.uart=JbcUart.snapshot();
}
// Espera cooperativa 1s para detectar OFF tardio; salida por UI16bytes/pasada.
static void trigger_capture_task() {
  if(!trigger_trace.active)return;
  const uint32_t now=millis();
  if(trigger_trace.collecting) {
    if((uint32_t)(now-trigger_trace.at)<TRIGGER_POST_MS)return;
    trigger_trace.collecting=false;
    trigger_capture.onAfter=trigger_on_count;trigger_capture.offAfter=trigger_off_count;
    trigger_capture.otherAfter=trigger_other_count;
    trigger_capture.bccAfter=console_bcc_total;trigger_capture.uartAfter=JbcUart.snapshot();
    trigger_capture.endMs=now;
  }
  if(ui_busy() || JbcUart.available())return;
  const unsigned long id=(unsigned long)trigger_trace.id;
  const uint8_t line=trigger_trace.line;
  int n=0;
  if(line==0)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu] FALLO MSE=0x%02X atMs=%lu estado=%u age=%lu limite=%u ms\r\n"),
      id,trigger_capture.address,(unsigned long)trigger_trace.at,trigger_capture.state,(unsigned long)trigger_capture.age,trigger_capture.timeout);
  else if(line==1)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu] Contadores ON=%lu OFF=%lu OTHER=%lu\r\n"),id,
      (unsigned long)trigger_capture.on,(unsigned long)trigger_capture.off,(unsigned long)trigger_capture.other);
  else if(line==2)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu] Ultimos ON=%lu OFF=%lu seen=%u (tiempos millis)\r\n"),id,
      (unsigned long)trigger_capture.lastOn,(unsigned long)trigger_capture.lastOff,trigger_capture.seen);
  else if(line==3)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu][UART] parity=%lu framing=%lu overrun=%lu dropped=%lu peak=%u\r\n"),id,
      (unsigned long)trigger_capture.uart.parity,(unsigned long)trigger_capture.uart.framing,
      (unsigned long)trigger_capture.uart.overrun,(unsigned long)trigger_capture.uart.dropped,trigger_capture.uart.peak);
  else if(line==4)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu] BCC=%lu edad enlace MSE=%lu FAE=%lu ms\r\n"),id,
      (unsigned long)trigger_capture.bcc,(unsigned long)trigger_capture.mseAge,(unsigned long)trigger_capture.faeAge);
  else if(line==5)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu] Series PRE=%u POST=%u; POST objetivo=%lu ms\r\n"),id,
      trigger_trace.preCount,trigger_trace.used-trigger_trace.preCount,(unsigned long)TRIGGER_POST_MS);
  else if(line<6+trigger_trace.used) {
    const uint8_t i=line-6;
    const TriggerTraceEntry &e=trigger_trace.saved[i];
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu][%s] t=%lu..%lu n=%lu v=%u len=%u b1=%u gapMax=%lu st=%u>%u %02X>%02X fid=%02X\r\n"),
      id,i<trigger_trace.preCount?"PRE":"POST",(unsigned long)e.first,(unsigned long)e.last,(unsigned long)e.repeats,
      e.value,e.len,e.second,(unsigned long)e.maxGap,e.before,e.after,e.src,e.dst,e.fid);
  } else if(line==6+trigger_trace.used)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu][POST] endMs=%lu ON=+%lu OFF=+%lu OTHER=+%lu BCC=+%lu\r\n"),id,
      (unsigned long)trigger_capture.endMs,(unsigned long)(trigger_capture.onAfter-trigger_capture.on),
      (unsigned long)(trigger_capture.offAfter-trigger_capture.off),(unsigned long)(trigger_capture.otherAfter-trigger_capture.other),
      (unsigned long)(trigger_capture.bccAfter-trigger_capture.bcc));
  else if(line==7+trigger_trace.used)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu][POST UART] parity=+%lu framing=+%lu overrun=+%lu dropped=+%lu\r\n"),id,
      (unsigned long)(trigger_capture.uartAfter.parity-trigger_capture.uart.parity),
      (unsigned long)(trigger_capture.uartAfter.framing-trigger_capture.uart.framing),
      (unsigned long)(trigger_capture.uartAfter.overrun-trigger_capture.uart.overrun),
      (unsigned long)(trigger_capture.uartAfter.dropped-trigger_capture.uart.dropped));
  else {
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu] FIN; fallos sin captura=%lu tramas POST sin detalle=%lu\r\n"),id,
      (unsigned long)trigger_trace.skipped,(unsigned long)trigger_trace.postOmitted);
    trigger_trace.active=false;
  }
  if(n>0 && n<(int)sizeof(ui_text)) {ui_len=(uint8_t)n;ui_pos=0;}
  else {
    // Nunca emitir una linea truncada ni retener una captura indefinidamente.
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[TRG#%lu] ERROR: linea de captura demasiado larga\r\n"),id);
    if(n>0 && n<(int)sizeof(ui_text)){ui_len=(uint8_t)n;ui_pos=0;}
    trigger_trace.active=false;
  }
  ++trigger_trace.line;
}

// Emit after the matching TRG block. No console writes in RX or ISR hooks.
static void suction_packet_report_task() {
  suction_packets.tick(millis());
  if(!suction_packets.active || suction_packets.collecting || trigger_trace.active ||
     ui_busy() || JbcUart.available())return;
  const unsigned long id=(unsigned long)suction_packets.id;
  const uint8_t line=suction_packets.line;
  int n;
  if(line==0)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[PKT#%lu] PRE=%u POST=%u ventana=1000ms datos=4bytes max; no RAW\r\n"),
      id,suction_packets.pre,suction_packets.used-suction_packets.pre);
  else if(line==1)
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[PKT#%lu] r:0=OK 1=BCC 2=LEN 3=STX 4=ESC 5=OVF 6=FORMA 7=CAD 8=PARCIAL\r\n"),id);
  else if(line<2+suction_packets.used) {
    const uint8_t i=line-2;const SuctionPacketEntry &e=suction_packets.saved[i];
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[PKT#%lu][%s] t=%lu %02X>%02X fid=%02X ctrl=%02X len=%u n=%u r=%u gate=%u st=%u d=%02X %02X %02X %02X\r\n"),
      id,i<suction_packets.pre?"PRE":"POST",(unsigned long)e.at,e.src,e.dst,e.fid,e.ctrl,e.len,e.n,e.reason,e.gate,e.state,
      e.data[0],e.data[1],e.data[2],e.data[3]);
  } else {
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[PKT#%lu] FIN omitidasNormal=%u importantes=%u fallosSinCaptura=%lu\r\n"),
      id,suction_packets.droppedNormal,suction_packets.droppedImportant,(unsigned long)suction_packets.skipped);
    suction_packets.active=false;
  }
  if(n>0 && n<(int)sizeof(ui_text)){ui_len=(uint8_t)n;ui_pos=0;}
  else suction_packets.active=false;
  ++suction_packets.line;
}

// Avisos por transicion: las perdidas de enlace no son timeouts del gatillo.
static void console_monitor_task() {
  static uint8_t states[2]={0,0},addresses[2]={0,0};
  static bool waiting_notice[2]={false,false};
  const uint32_t now=millis();
  for(uint8_t i=0;i<2;++i) {
    const uint8_t address=i?fae.addr:ADDR_MSE;
    const uint32_t last=i?g_fae_last_rx_ms:g_mse_last_rx_ms;
    if(addresses[i]!=address || (last==0 && states[i]!=0)) {addresses[i]=address;states[i]=0;waiting_notice[i]=false;}
    const bool live=g_link_up && last!=0 && (uint32_t)(now-last)<LINK_TIMEOUT_MS;
    if(live && states[i]!=1) {
      console_events.push(CE_LINK,i+1,address,states[i]==2?3:1);
      states[i]=1;
    } else if(!live && states[i]==1) {
      console_events.push(CE_LINK,i+1,address,2,(uint32_t)(now-last)); states[i]=2;
    } else if(!live && states[i]==0 && !waiting_notice[i] && now>=LINK_TIMEOUT_MS) {
      console_events.push(CE_LINK,i+1,address,0); waiting_notice[i]=true;
    }
  }
  static uint32_t checked=0;
  static JbcRxStats previous={};
  if((uint32_t)(now-checked)<500UL) return;
  checked=now;
  const JbcRxStats current=JbcUart.snapshot();
  if(current.parity!=previous.parity) console_events.push(CE_UART,0,0,current.parity-previous.parity,current.parity);
  if(current.framing!=previous.framing) console_events.push(CE_UART,1,0,current.framing-previous.framing,current.framing);
  if(current.overrun!=previous.overrun) console_events.push(CE_UART,2,0,current.overrun-previous.overrun,current.overrun);
  if(current.dropped!=previous.dropped) console_events.push(CE_UART,3,0,current.dropped-previous.dropped,current.dropped);
  previous=current;
}
// Inserta una linea en la consola existente: UI transmite hasta16bytes/pasada.
static void console_events_task() {
  if(ui_busy() || JbcUart.available()) return;
  ConsoleEvent e;
  int n=0;
  if(console_events.pop(e)) {
    switch(e.kind) {
    case CE_ADDR_CONFIRM:
      n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[ADDR] Consolidado MSE=0x%02X FAE=0x%02X\r\n"),e.a,e.b); break;
    case CE_ADDR_EXISTING:
      n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[ADDR][EEPROM] Par ya guardado MSE=0x%02X FAE=0x%02X\r\n"),e.a,e.b); break;
    case CE_ADDR_SAVED:
      n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[ADDR][EEPROM] Guardado verificado MSE=0x%02X FAE=0x%02X\r\n"),e.a,e.b); break;
    case CE_ADDR_FAILED:
      n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[ADDR][EEPROM] ERROR al guardar MSE=0x%02X FAE=0x%02X\r\n"),e.a,e.b); break;
    case CE_TRIGGER:
      n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[GATILLO][MSE 0x%02X] Sin refresco: %lu ms (limite %lu); inicia purga\r\n"),e.a,(unsigned long)e.value,(unsigned long)e.detail); break;
    case CE_LINK:
      if(e.value==2)
        n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[ENLACE][%s 0x%02X] Sin comunicacion: %lu ms sin tramas\r\n"),e.a==1?"MSE":"FAE",e.b,(unsigned long)e.detail);
      else
        n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[ENLACE][%s 0x%02X] %s\r\n"),e.a==1?"MSE":"FAE",e.b,e.value==0?"Esperando comunicacion":(e.value==3?"Comunicacion recuperada":"Comunicacion establecida"));
      break;
    case CE_UART:
      n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[UART1][%s] +%lu total=%lu\r\n"),e.a==0?"PARIDAD":(e.a==1?"FORMATO":(e.a==2?"OVERRUN_HW":"BUFFER_RX")),(unsigned long)e.value,(unsigned long)e.detail); break;
    }
  } else if(console_events.omitted) {
    n=snprintf_P(ui_text,sizeof(ui_text),PSTR("[CONSOLA] Avisos omitidos por cola llena: %lu\r\n"),(unsigned long)console_events.omitted);
    console_events.omitted=0;
  }
  if(n>0 && n<(int)sizeof(ui_text)) {ui_len=(uint8_t)n;ui_pos=0;}
}

// Cabecera unica: configuracion leida de EEPROM, antes de habilitar RX JBC.
// F() conserva los literales en flash; no reserva buffers RAM para los textos.
static void console_boot_header() {
  Serial.println(F("\r\n============================================================"));
  Serial.println(F("[BOOT] EMU MSE + FAE | Arduino Mega 2560"));
  Serial.println(F("[VERSION] Arduino " EMULATOR_VERSION));
  Serial.println(F("\r\n--- AUTOR / BUILD ---"));
  Serial.println(F("[BASE] Codigo original: by IceCube20"));
  Serial.println(F("[BUILD] Adaptaciones del emulador: UpPic | proyecto experimental"));
  Serial.println(F("[AVISO] Software sin garantias; puede contener errores."));
  Serial.println(F("[AVISO] Verifique montaje y funcionamiento; uso bajo su responsabilidad."));
  Serial.println(F("[AVISO] No validado para uso critico. Licencias originales conservadas."));

  Serial.println(F("\r\n--- COMUNICACION ---"));
  Serial.println(F("[USB] Consola: 115200 baudios"));
  Serial.println(F("[EMU] UART1 TX D18 / RX D19 | 250000 8E1 | RX 255 bytes"));
  Serial.print(F("[ADDR] MSE=0x")); Serial.print(ADDR_MSE, HEX);
  Serial.print(F(" | FAE=0x")); Serial.println(fae.addr, HEX);
  Serial.println(F("[ADDR] Par inicial; pendiente de confirmar con la estacion"));
  Serial.println(F("[LCD] Serial3 TX D14 / RX D15 | 115200 8N1 | RES D3 sin pulso"));
  Serial.print(F("[LCD] Espera inicial: ")); Serial.print(LCD_STARTUP_WAIT_MS);
  Serial.println(F(" ms; el bucle atiende EMU durante la espera"));

  Serial.println(F("\r\n--- CONFIGURACION ---"));
  Serial.print(g_suction_mode==SUCTION_MVE?F("[MVE local] Electrovalvula NC D"):F("[MSE] Bomba D")); Serial.print(RELAY_PIN);
  Serial.print(g_suction_identity_mode==SUCTION_MVE?F(" | bus MV EXPERIMENTAL"):F(" | bus MS"));
  Serial.print(F(" | purga=")); Serial.print(g_mse_purge_ms);
  Serial.print(F(" ms | watchdog=")); Serial.print(g_mse_trigger_timeout_ms);
  Serial.println(F(" ms"));
  Serial.print(F("[FAE] PWM D")); Serial.print(FAN_PWM_PIN);
  Serial.print(F(" | frecuencia=")); Serial.print(g_fan_pwm_hz);
  Serial.print(F(" Hz | ventiladores=")); Serial.println(g_fan_count);
  Serial.print(F("[FAE] Retraso de trabajo=")); Serial.print(fae.delaySecWork);
  Serial.println(F(" segundos"));
  Serial.print(F("[RPM1] Tacometro D")); Serial.print(FAN_TACH_PIN);
  Serial.print(F(" | escala=")); Serial.print(g_fan_rpm_scale); Serial.println(F(" RPM"));
  if(g_fan_count==2) {
    Serial.print(F("[RPM2] Tacometro D")); Serial.print(FAN2_TACH_PIN);
    Serial.print(F(" | escala=")); Serial.print(g_fan2_scale); Serial.println(F(" RPM"));
  }
  Serial.print(F("[VAC] A0 | ADC ref=")); Serial.print(vacuum_sensor.calibration().referenceMv);
  Serial.print(F("mV | 0kPa=")); Serial.print(vacuum_sensor.calibration().zeroMv);
  Serial.print(F("mV | fondo(mV)=")); Serial.print(vacuum_sensor.calibration().fullMv);
  Serial.println(F("mV | LCD real, calibracion fisica pendiente"));
  Serial.print(F("[BOMBA] PWM D7 OC4B, 50..100%, arranque250ms, potencia="));Serial.println(g_pump_power);
  Serial.print(F("[EEPROM] Ajustes v")); Serial.print(CFG_VERSION);
  Serial.println(F(" | filtros y contadores persistentes"));

  Serial.println(F("\r\n--- IDENTIDADES EMU ---"));
  Serial.print(F("[FW-MSE] "));
  const char *suctionIdentity=g_suction_identity_mode==SUCTION_MVE?MVE_FW_STR:MSE_FW_STR;
  for(uint8_t i=0;i<MSE_FW_LEN;++i) Serial.write(pgm_read_byte(&suctionIdentity[i]));
  Serial.println();
  Serial.print(F("[FW-FAE] "));
  for(uint8_t i=0;i<FAE_FW_LEN;++i) Serial.write(pgm_read_byte(&FAE_FW_STR[i]));
  Serial.println();

  if(g_suction_identity_mode==SUCTION_MVE)
    Serial.println(F("[IDENTIDAD] MV experimental: falta validar reconocimiento y ordenes en DME"));
  Serial.println(F("[IDENTIDAD] El tipo guardado se anuncia en bus tras reiniciar Arduino"));
  Serial.println(F("\r\n--- CONSOLA ---"));
  Serial.println(F("[CLI] menu / help / status / addr show"));
  Serial.println(F("[PRUEBA] reconectar 5..60 / reconectar estado (MSE-MVE)"));
  Serial.println(F("[DIAG] uart / gatillodiag / vacdiag / stress start 10"));
  Serial.println(F("[DIAG] Fallo gatillo: captura automatica PRE + POST 1 segundo"));
  Serial.println(F("============================================================"));
}

// Inicializa salidas apagadas y datos antes de habilitar la recepcion del bus.
void setup() {

  Serial.begin(115200);

  pinMode(RELAY_PIN, OUTPUT);
  relay_hw_write(RELAY_PIN, RELAY_ACTIVE_LOW, false);
  pinMode(RELAY2_PIN, OUTPUT);
  relay_hw_write(RELAY2_PIN, RELAY2_ACTIVE_LOW, false);
  fan_init();
  g_mse_last_rx_ms = 0;
  g_fae_last_rx_ms = 0;


  pinMode(VAC_SENSOR_PIN, INPUT);
  digitalWrite(VAC_SENSOR_PIN, LOW); // Sin pull-up: usar resistencia externa de deteccion.
  analogReference(DEFAULT);

  fae.suctionLevel = 3;
  fae.selectFlow = 100;
  fae.flow_x1000 = 0;
  fae.speed_rpm = 0;
  fae.intakeWork = 0;
  fae.delaySecWork = 10;
  fae.filterLife = 0;
  fae.filterSat = 0;
  fae.statError = 0;
  fae.continuous = 0;
  fae.pedalAct = 0;
  fae.pedalMode = 1;

  persist_load_cfg();
  persist_load_fae_devid();
  fae_filters_load();
  counters_load();

  lcd_init();

  console_boot_header();
  // Evitar acumular RX mientras se carga EEPROM o se imprime la cabecera.
  JbcUart.begin(250000, SERIAL_8E1);
  g_t_last_rx = millis();
}

// Prioridad: RX JBC, actuadores, LCD, consola, EEPROM y diagnosticos diferidos.
void loop() {
  reconnect_task();

  if (g_base_state != BASE_P02_ACTIVE)
    poll_rx_base();
  else
    poll_rx_p02();

  local_control.tick(millis());
  relay_set(g_pump_requested);
  mse_trigger_task();
  fae_task();
  fan_task();
  pump_task();
  counters_sync();
  fae_filters_task();

  mse_vacuum_task();
  alerts_update_task();

  lcd_startup_task();
  if (lcd_ready) {
    lcd_cfg_task();
    lcd_task();
  }

  cli_task();

  addresses_task();
  eeprom_task();
  console_monitor_task();
  fae_filters_persist_task(cfg_writing);
  counters_persist_task(cfg_writing || filter_writing);
  if (lcd_ready && !lcd_cfg_tx_pending && !lcd_cfg_extra_pending && !lcd_cfg_vac_pending) {
    addresses_lcd_task();
    firmware_info_lcd_task();
    counters_lcd_task();
    fae_filters_lcd_task();
    alerts_lcd_task();
    fan_lcd_task();
  }
#if DBG_SHOW_ERR
  counters_console_task(rx_diag_pending);
#else
  counters_console_task(false);
#endif
  rx_diag_task();
  jbc_diag_report_task();
  trigger_diag_task();
  console_events_task();
  trigger_capture_task();
  suction_packet_report_task();
  vacuum_diag_task();
  reconnect_report_task();

#if DBG_SHOW_ERR
  ui_task(rx_diag_pending || usage_console_line != 255);
#else
  ui_task(usage_console_line != 255);
#endif

  const uint32_t now = millis();
  if ((uint32_t)(now - g_t_last_rx) > 3500UL) {
    if (g_base_state == BASE_P02_ACTIVE) {
#if DBG_SHOW_PROTO
      Serial.println(F("[LINK] timeout -> BASE reset multipunto"));
#endif
    }
    suction_packets.record(millis(),g_pay,g_pay_len,SuctionPacketTrace::PK_STALE,ADDR_MSE,module_reconnect.phase,g_trg_state);
    g_base_state = BASE_IDLE;
    g_link_up = false;

    rx_reset();
    g_t_last_rx = now;
  }
}
