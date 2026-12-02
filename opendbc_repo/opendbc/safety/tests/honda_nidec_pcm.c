// Native harness for the Honda Nidec safety TX/forwarding hooks in stock PCM longitudinal mode.
#include <stdbool.h>
#include <string.h>

#include "fake_stm.h"
#include "can.h"

bool safety_tx_buffered_for_fwd = false;

#include "faults.h"
#include "safety.h"

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif

static CANPacket_t packet(int address, int bus, int length, const uint8_t *data) {
  CANPacket_t pkt = {0};
  pkt.addr = (unsigned int)address;
  pkt.bus = (unsigned int)bus;
  pkt.data_len_code = (unsigned int)length;
  if (data != NULL) {
    const unsigned int count = (length > 8) ? 8U : (unsigned int)length;
    memcpy(pkt.data, data, count);
  }
  return pkt;
}

EXPORT void honda_pcm_init(int param) {
  set_safety_hooks(SAFETY_HONDA_NIDEC, (uint16_t)param);
  relay_malfunction = false;
  controls_allowed = false;
}

EXPORT void honda_pcm_allow(int allowed) {
  controls_allowed = allowed != 0;
}

EXPORT int honda_pcm_allowed(void) {
  return controls_allowed ? 1 : 0;
}

EXPORT int honda_pcm_tx(int address, int bus, int length) {
  const uint8_t data[8] = {0};
  CANPacket_t pkt = packet(address, bus, length, data);
  return safety_tx_hook(&pkt) ? 1 : 0;
}

EXPORT int honda_pcm_fwd(int address, int bus, int length) {
  const uint8_t data[8] = {0};
  CANPacket_t pkt = packet(address, bus, length, data);
  return safety_fwd_hook(&pkt);
}

EXPORT int honda_pcm_cruise_edge(void) {
  // 0x326: ACC main on, then 0x17C: stock cruise engaged (rising edge).
  uint8_t main_on[8] = {0};
  main_on[3] = 0x10;  // bit 28
  CANPacket_t pkt = packet(0x326, 0, 8, main_on);
  safety_rx_hook(&pkt);

  uint8_t cruise[8] = {0};
  cruise[4] = 0x40;  // bit 38
  pkt = packet(0x17C, 0, 8, cruise);
  safety_rx_hook(&pkt);

  return controls_allowed ? 1 : 0;
}
