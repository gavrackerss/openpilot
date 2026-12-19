// Host-only tests with the pinned XNOR safety implementation and simulated clock.
#include <assert.h>
#include <math.h>
#include "opendbc/safety/tests/libsafety/safety.c"

static void reset_mode(uint16_t mode) {
  assert(set_safety_hooks(SAFETY_TESLA_LEGACY, mode) == 0);
  assert(safety_states_equal() && !safety_redundancy_fault);
  assert(!safety.hybrid_v221_requested && !safety.hybrid_v229_requested);
}

static void test_carrier(void) {
  CANPacket_t carrier = {.addr=0x659, .data_len_code=8, .data={[4]=0x40, [5]=0x48}};
  CANPacket_t other = {.addr=0x123, .data_len_code=8};
  reset_mode(16);
  timer_cnt = UINT32_MAX - 90000U;
  assert(!safety_tx_hook(&carrier));
  assert(safety.hybrid_v221_requested && safety.hybrid_v229_requested && !safety.controls_allowed);
  assert(safety_fwd_hook_packet(0, &carrier) == -1);
  assert(safety_fwd_hook_packet(2, &carrier) == -1);
  assert(safety_states_equal());
  timer_cnt += 150001U;
  (void)safety_rx_hook(&other);
  assert(!safety.hybrid_v221_requested && safety.hybrid_v229_requested);
  timer_cnt += 100000U;
  (void)safety_rx_hook(&other);
  assert(!safety.hybrid_v221_requested && !safety.hybrid_v229_requested);
  assert(!safety_tx_hook(&carrier));
  carrier.data[5] |= 1U;
  assert(!safety_tx_hook(&carrier));
  assert(!safety.hybrid_v221_requested && !safety.hybrid_v229_requested);
  assert(safety_states_equal() && !safety.controls_allowed);
}

static void test_steer(int speed_mm, int angle, int previous, bool expected) {
  reset_mode(16);
  SAFETY_SET(controls_allowed, true);
  SAFETY_SET(vehicle_speed.min, speed_mm);
  SAFETY_SET(vehicle_speed.max, speed_mm);
  SAFETY_SET(desired_angle_last, previous);
  unsigned raw = (unsigned)(16384 + angle);
  CANPacket_t packet = {.addr=0x488, .data_len_code=4, .data={raw >> 8, raw & 255U, 0x40}};
  bool allowed = safety_tx_hook(&packet);
  if (allowed != expected) fprintf(stderr, "unexpected steer decision speed=%d angle=%d previous=%d\n", speed_mm, angle, previous);
  assert(allowed == expected && safety_states_equal());
}

// Host-only counterfactual. No data leaves libsafety. Speeds are mm/s,
// angles are in tenths of a degree. No state from an earlier run is reused.
static void test_reentry_sequence(int sign, bool measured_restart) {
  reset_mode(16 | 64 | 1);
  CANPacket_t carrier = {.addr=0x659, .data_len_code=8, .data={[5]=0x48}};
  const int speed[] = {7419, 7453, 7483, 7500};
  const int measured[] = {54, 53, 53, 52};
  const int request[] = {1, 1, 0, 0};
  timer_cnt = 0U;
  assert(!safety_tx_hook(&carrier));
  for (int i=0; i<4; ++i) {
    timer_cnt += 20000U;
    SAFETY_SET(vehicle_speed.min, speed[i]);
    SAFETY_SET(vehicle_speed.max, speed[i]);
    SAFETY_SET(angle_meas.values[0], sign*measured[i]);
    SAFETY_SET(controls_allowed, i!=0);
    int angle = sign*request[i];
    if (measured_restart && i==1) {
      angle = safety.angle_meas.values[0];
    } else if (measured_restart && i>1) {
      const double v = speed[i]/1000.;
      const double vm = (3.+9.81*.06)*15.*2.96*(1.+.0005666493436310427*v*v)*180./(M_PI*v*v);
      const int step = (int)floor(10.*fmin(5.,.02*vm));
      const int previous = safety.desired_angle_last;
      angle = safety_clamp_int(angle,previous-step,previous+step);
    }
    const unsigned raw = (unsigned)(16384 + angle);
    CANPacket_t packet = {.addr=0x488, .data_len_code=4, .data={raw>>8,raw&255U,0x40U+i}};
    packet.data[3] = (uint8_t)(0x88U+4U+packet.data[0]+packet.data[1]+packet.data[2]);
    assert(!safety_tx_hook(&packet));
    assert(safety.hybrid_steer_sample == (measured_restart && i>0));
    assert(safety_states_equal() && !safety_redundancy_fault);
  }
  if (measured_restart) assert(safety.desired_angle_last==0);
}

static void test_aeb(uint16_t mode, unsigned address) {
  reset_mode(mode);
  CANPacket_t packet = {.addr=address, .bus=2, .data_len_code=8, .data={[2]=1}};
  bool valid = false;
  assert(safety_receive_packet(2, &packet, &valid) == 0 && valid);
  assert(safety.tesla_stock_aeb && safety_states_equal());
  assert(safety_fwd_hook_packet(2, &packet) == 0);
  packet.data_len_code = 3;
  assert(safety_receive_packet(2, &packet, &valid) == -1 && !valid);
  packet.data_len_code = 8;
  packet.bus = 0;
  assert(!safety_tx_hook(&packet));
  packet.bus = 2;
  packet.data[2] = 0;
  assert(safety_receive_packet(2, &packet, &valid) == -1 && valid);
  assert(!safety.tesla_stock_aeb && safety_states_equal());
  packet.data[2] = 1;
  SAFETY_SET(relay_malfunction, true);
  assert(safety_receive_packet(2, &packet, &valid) == -1);
  printf("Stock AEB 0x%x mode %u first frame, release, malformed and relay checks passed\n", address, mode);
}

static void test_extension_isolation(void) {
  reset_mode(16 | 64 | 1);
  SAFETY_SET(controls_allowed, true);
  CANPacket_t carrier = {.addr=0x659, .data_len_code=8, .data={[5]=0x48}};
  CANPacket_t steer = {.addr=0x488, .data_len_code=4, .data={0x40,0,0x41,0x0d}};
  assert(!safety_tx_hook(&steer) && !safety.hybrid_steer_sample);
  assert(!safety_tx_hook(&carrier));
  assert(!safety_tx_hook(&steer) && safety.hybrid_steer_sample);
  timer_cnt += 20001U;
  CANPacket_t unrelated = {.addr=0x123, .data_len_code=8};
  (void)safety_rx_hook(&unrelated);
  assert(!safety.hybrid_steer_sample);
  steer.data[3] ^= 1U;
  assert(!safety_tx_hook(&steer) && !safety.hybrid_steer_sample);
  steer.data[3] ^= 1U;
  assert(!safety_tx_hook(&steer) && safety.hybrid_steer_sample);
  carrier.data[5] |= 1U;
  assert(!safety_tx_hook(&carrier) && !safety.hybrid_steer_sample);
  assert(safety_states_equal());
  puts("Hybrid template isolation, checksum, expiry and cancellation passed");
}

static void test_handover(void) {
  CANPacket_t heartbeat = {.addr=0x659, .data_len_code=8, .data={[5]=0x48}};
  CANPacket_t steer = {.addr=0x488, .data_len_code=4, .data={0x40,0,0x41,0x0d}};
  CANPacket_t idle = {.addr=0x488, .bus=2, .data_len_code=4};
  CANPacket_t veto[] = {
    {.addr=0x488, .bus=2, .data_len_code=4, .data={[2]=0x40}},
    {.addr=0x488, .bus=2, .data_len_code=4, .data={[2]=0x80}},
    {.addr=0x488, .bus=2, .data_len_code=3},
    {.addr=0x20a, .data_len_code=8, .data={[0]=8}},
    {.addr=0x370, .data_len_code=8, .data={[4]=0xc0}},
    {.addr=0x370, .data_len_code=8, .data={[2]=0x90}},
  };
  for (size_t i=0; i<sizeof(veto)/sizeof(veto[0]); ++i) {
    reset_mode(81);
    SAFETY_SET(controls_allowed, true);
    timer_cnt = UINT32_MAX - 10000U;
    assert(!safety_tx_hook(&heartbeat));
    assert(!safety_tx_hook(&steer) && safety.hybrid_hold_candidate);
    timer_cnt += 20000U;
    assert(safety_rx_hook(&idle) && safety.hybrid_steer_sample);
    ++timer_cnt;
    assert(safety_rx_hook(&idle) && !safety.hybrid_steer_sample && safety.hybrid_hold_candidate);
    timer_cnt += 39999U;
    assert(safety_rx_hook(&idle) && safety.hybrid_hold_candidate);
    ++timer_cnt;
    assert(safety_rx_hook(&idle) && !safety.hybrid_hold_candidate);
    assert(!safety_tx_hook(&steer) && safety.hybrid_steer_sample);
    (void)safety_rx_hook(&veto[i]);
    assert(!safety.hybrid_hold_candidate && !safety.hybrid_steer_sample);
    (void)safety_rx_hook(&idle);
    assert(!safety.hybrid_hold_candidate && !safety.hybrid_steer_sample);
    assert(safety_states_equal() && !safety_redundancy_fault);
  }
  // Separately reproduce the three historical rate rejections, then
  // verify the measured-angle starting point within the same envelope.
  for (int sign=-1; sign<=1; sign+=2) {
    test_steer(7453, sign, 54*sign, false);
    test_steer(7483, 0, 53*sign, false);
    test_steer(7500, 0, 53*sign, false);
    test_steer(7453, 53*sign, 54*sign, true);
    test_steer(7483, 20*sign, 53*sign, true);
    test_steer(7500, 0, 20*sign, true);
  }
  puts("Hybrid handover expiry, six vetoes, no stale revival and mirrored re-entry tests passed");
}

int main(void) {
  test_handover();
  for (int sign=-1; sign<=1; sign+=2) {
    test_reentry_sequence(sign, false);
    test_reentry_sequence(sign, true);
  }
  puts("Continuous mirrored historical restart and rejected original sequence passed");
  test_extension_isolation();
  test_carrier();
  for (int i=0; i<=200; ++i) {
    double v = fmax(1., i/4.);
    double cap = (3.+9.81*.06)*15.*2.96*(1.+0.0005666493436310427*v*v)*180./(M_PI*v*v);
    for (int sign=-1; sign<=1; sign+=2) {
      int maximum = sign*(int)round(10.*fmin(360.,cap));
      int step = sign*(int)round(10.*fmin(5.,.02*cap));
      test_steer(250*i, step, 0, true);
      test_steer(250*i, maximum, maximum, true);
      if (i >= 80) test_steer(250*i, sign*1000, 0, false);
    }
  }
  puts("Panda accepted 804 legacy steering vectors and rejected 242 excessive steps");
  for (int flags=1; flags<=193; flags+=64) {
    test_aeb(flags | 16 | 4, 0x2bf);
    test_aeb(flags | 32 | 4, 0x2bf);
    test_aeb(flags | 8, 0x2b9);
  }
  reset_mode(16);
  CANPacket_t other = {.addr=0x123, .data_len_code=8};
  safety_b.state.relay_malfunction = true;
  assert(safety_fwd_hook_packet(0, &other) == -1);
  assert(safety_redundancy_fault && current_copy == &safety_a);
  puts("Dual-copy fault injection passed");
}
