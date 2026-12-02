#pragma once
#include <Arduino.h>
#include <util/atomic.h>
#if !defined(__AVR_ATmega2560__)
#error "UART diagnostic supports Arduino Mega 2560 only"
#endif
struct JbcRxStats { uint32_t parity, framing, overrun, dropped; uint8_t peak; };
class JbcDiagnosticSerial : public HardwareSerial {
public:
  JbcDiagnosticSerial();
  void receive_irq();
  int available() override;
  int read() override;
  int peek() override;
  JbcRxStats snapshot();
private:
  // Independent RX storage: no change to the Arduino core object layout.
  volatile uint8_t head_=0, tail_=0;
  uint8_t rx_[256];
  volatile uint32_t parity_=0, framing_=0, overrun_=0, dropped_=0;
  volatile uint8_t peak_=0;
};
extern JbcDiagnosticSerial JbcUart;
void jbc_diag_request();
void jbc_diag_report_task();
