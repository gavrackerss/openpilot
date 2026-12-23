// Desktop only. Compile against the exact 0.11.2 opendbc tree and replay one
// internal-Panda classic CAN stream from stdin. No device interfaces.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "opendbc/safety/tests/libsafety/safety.c"

static TeslaLegacyHudForwardData *steering_slot(void) {
  const size_t count = sizeof(tesla_legacy_hud_forward_data) / sizeof(tesla_legacy_hud_forward_data[0]);
  for (size_t i = 0U; i < count; ++i) {
    if (tesla_legacy_hud_forward_data[i].addr == 0x488) return &tesla_legacy_hud_forward_data[i];
  }
  assert(false);
  return NULL;
}

int main(void) {
  assert(set_safety_hooks(SAFETY_TESLA_LEGACY, 81U) == 0);
  unsigned char raw[16];
  size_t n;
  while ((n = fread(raw, 1, sizeof(raw), stdin)) != 0U) {
    assert(n == sizeof(raw) && raw[7] <= 8U && (raw[6] & 0x7FU) <= 2U);
    timer_cnt = (uint32_t)raw[0] | ((uint32_t)raw[1] << 8) |
                ((uint32_t)raw[2] << 16) | ((uint32_t)raw[3] << 24);
    CANPacket_t packet = {
      .addr = (uint32_t)raw[4] | ((uint32_t)raw[5] << 8),
      .bus = raw[6] & 3U,
      .data_len_code = raw[7],
    };
    for (unsigned i = 0U; i < 8U; ++i) packet.data[i] = raw[8U + i];

    if ((raw[6] & 0x80U) != 0U) {
      bool direct = safety_tx_hook(&packet);
      if ((packet.addr == 0x488U) && (GET_LEN(&packet) == 4U)) {
        TeslaLegacyHudForwardData *slot = steering_slot();
        printf("H %u %u %u %u %u %u %u ", timer_cnt, direct, controls_allowed,
               tesla_legacy_op_hybrid_native_ap, slot->valid,
               timer_cnt - slot->last_capture_ts, timer_cnt - slot->last_apply_ts);
        for (unsigned i = 0U; i < 4U; ++i) printf("%02x", packet.data[i]);
        putchar('\n');
      }
    } else {
      CANPacket_t forwarded = packet;
      int dest = safety_fwd_hook_pkt(packet.bus, &forwarded);
      if ((packet.bus == 2U) && (packet.addr == 0x488U) && (GET_LEN(&packet) == 4U)) {
        bool changed = memcmp(packet.data, forwarded.data, 4U) != 0;
        printf("C %u %u %u %u %u %u %d ", timer_cnt, changed,
               controls_allowed, tesla_legacy_op_hybrid_native_ap,
               tesla_legacy_stock_lkas, tesla_legacy_coop_rearm_active, dest);
        for (unsigned i = 0U; i < 4U; ++i) printf("%02x", forwarded.data[i]);
        putchar('\n');
      }
      (void)safety_rx_hook(&packet);
    }
  }
  assert(feof(stdin));
  return 0;
}
