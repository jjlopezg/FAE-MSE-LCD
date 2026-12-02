// UART1 diagnostic adapter for the official Arduino AVR HardwareSerial core.
// Own 256-byte RX ring; original parity discard policy, TX and baud setup.
#include "JbcUartDiag.h"
#include <HardwareSerial_private.h>
#include <stdio.h>

JbcDiagnosticSerial JbcUart;
JbcDiagnosticSerial::JbcDiagnosticSerial()
  : HardwareSerial(&UBRR1H,&UBRR1L,&UCSR1A,&UCSR1B,&UCSR1C,&UDR1) {}
void JbcDiagnosticSerial::receive_irq() {
  // Capture flags BEFORE reading UDR1: they belong to this received byte.
  const uint8_t status=UCSR1A;
  const uint8_t value=UDR1;
  if(status & _BV(FE1)) ++framing_;
  if(status & _BV(DOR1)) ++overrun_;
  if(status & _BV(UPE1)) { ++parity_; return; }
  const uint8_t next=(uint8_t)(head_+1);
  if(next==tail_) { ++dropped_; return; }
  rx_[head_]=value;
  head_=next;
  const uint8_t used=(uint8_t)(next-tail_);
  if(used>peak_) peak_=used;
}
// Single producer ISR / single consumer main; 8-bit indices are atomic on AVR.
int JbcDiagnosticSerial::available() { return (uint8_t)(head_-tail_); }
int JbcDiagnosticSerial::peek() { return head_==tail_ ? -1 : rx_[tail_]; }
int JbcDiagnosticSerial::read() {
  if(head_==tail_)return -1;
  const uint8_t value=rx_[tail_];
  tail_=(uint8_t)(tail_+1);
  return value;
}
JbcRxStats JbcDiagnosticSerial::snapshot() {
  JbcRxStats result;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    result.parity=parity_;result.framing=framing_;result.overrun=overrun_;
    result.dropped=dropped_;result.peak=peak_;
  }
  return result;
}
ISR(USART1_RX_vect) { JbcUart.receive_irq(); }
ISR(USART1_UDRE_vect) { JbcUart._tx_udr_empty_irq(); }
// No reference to Serial1: its core object/ISRs must not be linked as well.
static JbcRxStats report;
static uint8_t reportLine=2;
void jbc_diag_request() { report=JbcUart.snapshot();reportLine=0; }
void jbc_diag_report_task() {
  if(reportLine>=2 || JbcUart.available()) return;
  char line[64];int n;
  if(reportLine==0)
    n=snprintf(line,sizeof(line),"[UART1] parity=%lu framing=%lu\r\n",
      (unsigned long)report.parity,(unsigned long)report.framing);
  else
    n=snprintf(line,sizeof(line),"[UART1] overrun=%lu dropped=%lu peak=%u\r\n",
      (unsigned long)report.overrun,(unsigned long)report.dropped,(unsigned)report.peak);
  if(n<=0 || n>=(int)sizeof(line)) {reportLine=2;return;}
  if(Serial.availableForWrite()<n)return;
  Serial.write((const uint8_t*)line,n);++reportLine;
}
