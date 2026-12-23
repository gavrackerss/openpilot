// Desktop only. Replay one internal-Panda classic CAN stream from stdin.
#include <assert.h>
#include <stdio.h>
#include "opendbc/safety/tests/libsafety/safety.c"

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
      int desired_before = safety.desired_angle_last;
      int measured_before = safety.angle_meas.values[0];
      int speed_before = safety.vehicle_speed.min;
      assert(!safety_tx_hook(&packet));
      if ((packet.addr == 0x488U) && (GET_LEN(&packet) == 4U)) {
        printf("H %u %u %u %u %u %u %u %u %u %u %u %u %d %d %d %d %d ", timer_cnt,
               safety.hybrid_steer_sample, safety.hybrid_hold_candidate,
               safety.controls_allowed, safety.hybrid_observed, safety.hybrid_native_steering,
               safety.steering_disengage, safety.brake_pressed, safety.tesla_stock_aeb,
               safety.relay_malfunction, safety.safety_rx_checks_invalid,
               hybrid_frame_ok(&packet, true), measured_before, desired_before, speed_before,
               safety.angle_meas.values[0], safety.desired_angle_last);
        for (unsigned i = 0U; i < 4U; ++i) printf("%02x", packet.data[i]);
        putchar('\n');
      }
    } else {
      bool valid = false;
      int dest = safety_receive_packet(packet.bus, &packet, &valid);
      if ((packet.bus == 2U) && (packet.addr == 0x488U) && (GET_LEN(&packet) == 4U)) {
        printf("C %u %u %u %u %u %u %u %u %u %d ", timer_cnt,
               timer_cnt - safety.hybrid_steer_us, safety.hybrid_selected_op,
               safety.hybrid_hold_candidate, safety.controls_allowed, valid,
               safety.hybrid_native_steering, safety.steering_disengage,
               safety.brake_pressed, dest);
        for (unsigned i = 0U; i < 4U; ++i) printf("%02x", safety.hybrid_selected[i]);
        putchar('\n');
      }
    }
    assert(safety_states_equal() && !safety_redundancy_fault);
  }
  assert(feof(stdin));
  return 0;
}
