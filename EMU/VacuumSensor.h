#pragma once
#include <stdint.h>
#include "VacuumConfig.h"

// Logica independiente del hardware para probar ADC, filtrado y fallos.
// No reserva memoria dinamica ni escribe EEPROM; sample() se llama desde loop.
class VacuumSensor {
 public:
  const VacuumCalibration &calibration() const { return cal_; }
  bool configure(const VacuumCalibration &c) {
    if(!vacuumCalibrationValid(c)) return false;
    cal_=c; good_=0; filter_ready_=false; sampled_=false; return true;
  }
  void sample(uint32_t now, uint16_t a, uint16_t b, uint16_t c) {
    adc_ = median(a, b, c);
    raw_mv_ = (uint16_t)(((uint32_t)adc_ * cal_.referenceMv + 511UL) / 1023UL);
    sampled_ = true;
    last_ms_ = now;
    if (raw_mv_ < VAC_VALID_LOW_MV || (raw_mv_ > VAC_VALID_HIGH_MV || adc_ >= 1020)) {
      good_ = 0;
      filter_ready_ = false;
      return;
    }
    const int32_t next = (int32_t)raw_mv_ * 256L;
    if (!filter_ready_) {
      filtered_q8_ = next;
      filter_ready_ = true;
    } else {
      // Acumulador firmado Q8: evita desbordamientos aparentes y truncado a mV.
      filtered_q8_ += (next - filtered_q8_) / 8L;
    }
    if (good_ < VAC_GOOD_SAMPLES) ++good_;
  }

  bool valid(uint32_t now) const {
    return sampled_ && good_ >= VAC_GOOD_SAMPLES && (uint32_t)(now - last_ms_) <= VAC_STALE_MS;
  }
  uint8_t percent(uint32_t now) const {
    if (!valid(now)) return 0;
    return toPercent(filteredMv());
  }
  uint16_t vacuumDeciKpa(uint32_t now) const {
    if (!valid(now)) return 0;
    return scaled(filteredMv(), cal_.rangeKpa*10U);
  }
  const char *error(uint32_t now) const {
    if (!sampled_) return "SIN_MUESTRA";
    if ((uint32_t)(now - last_ms_) > VAC_STALE_MS) return "ANTIGUA";
    if (raw_mv_ < VAC_VALID_LOW_MV) return "BAJA";
    if ((raw_mv_ > VAC_VALID_HIGH_MV || adc_ >= 1020)) return "ALTA";
    if (good_ < VAC_GOOD_SAMPLES) return "ESTABILIZANDO";
    return "OK";
  }
  uint16_t adc() const { return adc_; }
  uint16_t rawMv() const { return raw_mv_; }
  uint16_t filteredMv() const {
    return filter_ready_ ? (uint16_t)((filtered_q8_ + 128L) / 256L) : 0;
  }
  uint32_t age(uint32_t now) const { return sampled_ ? (uint32_t)(now - last_ms_) : 0; }
  uint8_t toPercent(uint16_t mv) const { return (uint8_t)scaled(mv, 100); }
  static uint16_t median(uint16_t a, uint16_t b, uint16_t c) {
    return a > b ? (b > c ? b : (a > c ? c : a)) : (a > c ? a : (b > c ? c : b));
  }

 private:
  uint16_t scaled(uint16_t mv, uint16_t full) const {
    if (mv >= cal_.zeroMv) return 0;
    if (mv <= cal_.fullMv) return full;
    const uint16_t span = cal_.zeroMv - cal_.fullMv;
    return (uint16_t)(((uint32_t)(cal_.zeroMv - mv) * full + span / 2U) / span);
  }
  VacuumCalibration cal_ = vacuumDefaults();
  uint16_t adc_ = 0, raw_mv_ = 0;
  int32_t filtered_q8_ = 0;
  uint32_t last_ms_ = 0;
  uint8_t good_ = 0;
  bool sampled_ = false, filter_ready_ = false;
};
