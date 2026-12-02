#pragma once
#include <stdint.h>
// Valores iniciales nominales; menu MSE permite calibrar y guardar en EEPROMv10.
static const uint16_t VAC_ADC_REFERENCE_MV=5000, VAC_ZERO_MV=4500, VAC_FULL_MV=500;
static const uint16_t VAC_VALID_LOW_MV=200, VAC_VALID_HIGH_MV=4800;
static const uint16_t VAC_PERIOD_MS=50, VAC_STALE_MS=300;
static const uint8_t VAC_GOOD_SAMPLES=3;
struct VacuumCalibration {
  uint16_t rangeKpa,zeroMv,fullMv,referenceMv;
};
static inline VacuumCalibration vacuumDefaults() {
  VacuumCalibration c={100,VAC_ZERO_MV,VAC_FULL_MV,VAC_ADC_REFERENCE_MV};return c;
}
static inline bool vacuumCalibrationValid(const VacuumCalibration &c) {
  return c.rangeKpa>=10 && c.rangeKpa<=100 && c.referenceMv>=4500 && c.referenceMv<=5500 &&
    c.fullMv>=250 && c.fullMv<=4250 && c.zeroMv<=4750 && c.zeroMv>=c.fullMv+500 && c.zeroMv<c.referenceMv;
}
