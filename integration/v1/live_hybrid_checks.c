// Dual-copy UBSan behavioral tests for integration/v1/hybrid-live-firmware.patch.
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "opendbc/safety/tests/libsafety/safety.c"

static uint8_t sum_ck(const uint8_t *d, unsigned len, uint32_t seed) {
  uint32_t s = seed;
  for (unsigned i = 0U; i < (len - 1U); ++i) {
    s += d[i];
  }
  return (uint8_t)(s & 0xFFU);
}

static CANPacket_t make_das_control(unsigned addr, uint8_t bus, uint8_t acc_state,
                                    uint8_t counter, uint8_t aeb_event,
                                    uint16_t raw_min, uint16_t raw_max,
                                    uint16_t raw_jmin, uint16_t raw_jmax) {
  CANPacket_t p = {.addr = addr, .bus = bus, .data_len_code = 8};
  p.data[1] = (uint8_t)((acc_state & 0x0FU) << 4);
  p.data[2] = (uint8_t)((aeb_event & 0x03U) | ((raw_jmin & 0x3FU) << 2));
  p.data[3] = (uint8_t)(((raw_jmin >> 6) & 0x07U) | ((raw_jmax & 0x1FU) << 3));
  p.data[4] = (uint8_t)(((raw_jmax >> 5) & 0x07U) | ((raw_min & 0x1FU) << 3));
  p.data[5] = (uint8_t)(((raw_min >> 5) & 0x0FU) | ((raw_max & 0x0FU) << 4));
  p.data[6] = (uint8_t)(((raw_max >> 4) & 0x1FU) | ((counter & 0x07U) << 5));
  p.data[7] = sum_ck(p.data, 8U, 0xBBU);  // 0x2B9 seed shared by 0x2BF
  return p;
}

static CANPacket_t make_steer(uint8_t bus, int angle_tenth_deg, uint8_t ctrl_type, uint8_t counter) {
  unsigned raw = (unsigned)(16384 + angle_tenth_deg);
  CANPacket_t p = {.addr = 0x488U, .bus = bus, .data_len_code = 4};
  p.data[0] = (uint8_t)((raw >> 8) & 0xFFU);
  p.data[1] = (uint8_t)(raw & 0xFFU);
  p.data[2] = (uint8_t)(((ctrl_type & 0x03U) << 6) | (counter & 0x0FU));
  p.data[3] = sum_ck(p.data, 4U, 0x8CU);  // 0x488 seed
  return p;
}

static void check_sync(void) {
  assert(safety_states_equal() && !safety_redundancy_fault);
}

static void test_non_hybrid_native_dispatch(void) {
  // param=17 (main HW2, LONG_CONTROL, no OP_STALK_ENABLE)
  assert(set_safety_hooks(SAFETY_TESLA_LEGACY, 17U) == 0);
  assert(!safety_setup.tesla_hybrid_extension_active);
  CANPacket_t st = make_steer(2U, 0, 0U, 1U);
  assert(safety_fwd_hook_pkt(2, &st) == -1);
  check_sync();

  // param=21 (external HW2, LONG_CONTROL, no OP_STALK_ENABLE)
  assert(set_safety_hooks(SAFETY_TESLA_LEGACY, 21U) == 0);
  assert(!safety_setup.tesla_hybrid_extension_active);
  CANPacket_t das = make_das_control(0x2BFU, 2U, 0U, 2U, 0U, 375U, 375U, 511U, 0U);
  assert(safety_fwd_hook_pkt(2, &das) == -1);
  CANPacket_t aeb = make_das_control(0x2BFU, 2U, 4U, 3U, 1U, 288U, 375U, 511U, 0U);
  assert(safety_rx_hook(&aeb));
  assert(safety_fwd_hook_pkt(2, &aeb) == 0);
  check_sync();
  puts("Non-hybrid native XNOR dispatch passed");
}

static void test_hybrid_standby_and_v229_both_pandas(void) {
  for (int external = 0; external <= 1; ++external) {
    const uint16_t param = external ? (1U | 4U | 16U | 64U | 128U) : (1U | 16U | 64U | 128U);
    const unsigned das_addr = external ? 0x2BFU : 0x2B9U;
    assert(set_safety_hooks(SAFETY_TESLA_LEGACY, param) == 0);
    assert(safety_setup.tesla_hybrid_extension_active);
    timer_cnt = 1000000U;

    // 0x659 internal carrier: Hybrid (bit6=0x40) + V229 (bit3=0x08)
    CANPacket_t c659 = {.addr = 0x659U, .bus = 0U, .data_len_code = 8, .data = {[5] = 0x48U}};
    assert(!safety_tx_hook(&c659));  // consumed internally, never transmitted
    assert(safety.tl.op_hybrid_native_ap && safety.tl.v229_request);
    assert(safety_fwd_hook_pkt(0, &c659) == -1);
    assert(safety_fwd_hook_pkt(2, &c659) == -1);
    check_sync();

    // Standby forwarding with no OP template: genuine native 0x2B9/0x2BF MUST pass untouched
    // (prevents Tesla HUD AEB-unavailable error in Park/standby).
    CANPacket_t native_das = make_das_control(das_addr, 2U, 0U, 5U, 0U, 375U, 375U, 511U, 0U);
    CANPacket_t fwd_copy = native_das;
    assert(safety_fwd_hook_pkt(2, &fwd_copy) == 0);
    assert(memcmp(fwd_copy.data, native_das.data, 8U) == 0);
    check_sync();

    // Disengaged V229 priming template (ACC_ON=4, accel -1.4..+1.8 => raw 340..420, jerk 492..9)
    timer_cnt += 20000U;
    CANPacket_t prime = make_das_control(das_addr, 0U, 4U, 0U, 0U, 340U, 420U, 492U, 9U);
    assert(!safety_tx_hook(&prime));  // template captured, never direct TX
    assert(safety.tl.v229_tmpl_valid && !safety.tl.v229_tmpl_needs_long);
    timer_cnt += 10000U;
    CANPacket_t carrier = make_das_control(das_addr, 2U, 0U, 6U, 0U, 375U, 375U, 511U, 0U);
    assert(safety_fwd_hook_pkt(2, &carrier) == 0);
    assert((carrier.data[1] >> 4) == 4U);          // priming ACC_ON applied
    assert((carrier.data[6] >> 5) == 6U);          // native AP counter preserved
    assert(carrier.data[7] == sum_ck(carrier.data, 8U, 0xBBU));
    check_sync();

    // Active acceleration template while controls_allowed=true
    SAFETY_SET(controls_allowed, true);
    timer_cnt += 20000U;
    CANPacket_t accel = make_das_control(das_addr, 0U, 4U, 0U, 0U, 375U, 410U, 492U, 9U);
    assert(!safety_tx_hook(&accel));
    timer_cnt += 10000U;
    CANPacket_t carrier2 = make_das_control(das_addr, 2U, 0U, 7U, 0U, 375U, 375U, 511U, 0U);
    assert(safety_fwd_hook_pkt(2, &carrier2) == 0);
    uint32_t out_max = (GET_BYTES_LE(&carrier2, 5, 2) >> 4) & 0x1FFU;
    assert(out_max == 410U);
    assert((carrier2.data[6] >> 5) == 7U);
    assert(carrier2.data[7] == sum_ck(carrier2.data, 8U, 0xBBU));
    check_sync();

    // Genuine physical AEB (aeb_event == 1) MUST pass byte-for-byte untouched even with
    // active V229 template and IGNORE_STOCK_AEB flag!
    timer_cnt += 10000U;
    CANPacket_t aeb = make_das_control(das_addr, 2U, 4U, 1U, 1U, 288U, 375U, 511U, 0U);
    CANPacket_t aeb_orig = aeb;
    assert(safety_fwd_hook_pkt(2, &aeb) == 0);
    assert(memcmp(aeb.data, aeb_orig.data, 8U) == 0);
    check_sync();

    // Dual-copy fault injection on payload substitution
    safety_b.state.tl.v229_tmpl_l ^= 0x10U;
    CANPacket_t carrier3 = make_das_control(das_addr, 2U, 0U, 2U, 0U, 375U, 375U, 511U, 0U);
    assert(safety_fwd_hook_pkt(2, &carrier3) == -1);
    assert(safety_redundancy_fault);
    safety_redundancy_fault = false;
  }
  puts("Hybrid standby forwarding, V229 priming/active substitution, AEB priority and dual-copy fault injection passed");
}

static void test_hybrid_steering_and_hold(void) {
  assert(set_safety_hooks(SAFETY_TESLA_LEGACY, 1U | 16U | 64U) == 0);
  timer_cnt = 500000U;
  CANPacket_t c659 = {.addr = 0x659U, .bus = 0U, .data_len_code = 8, .data = {[5] = 0x48U}};
  assert(!safety_tx_hook(&c659));
  SAFETY_SET(controls_allowed, true);
  SAFETY_SET(vehicle_speed.min, 10000);
  SAFETY_SET(vehicle_speed.max, 10000);

  // Excessive step (+7.0 deg > boosted VM limit of ~5.0 deg/frame at 10 m/s) must be rejected by safety
  CANPacket_t bad_st = make_steer(0U, 70, 1U, 1U);
  assert(!safety_tx_hook(&bad_st));
  assert(safety.tl.hud[3].valid == 0U);

  // Zero counter must be rejected by hud_tx_has_valid_counter
  CANPacket_t zero_cnt = make_steer(0U, 10, 1U, 0U);
  assert(!safety_tx_hook(&zero_cnt));
  assert(safety.tl.hud[3].valid == 0U);

  // Send validated OP steering template (+1.0 deg, ctrl_type=1, counter=1)
  CANPacket_t op_st = make_steer(0U, 10, 1U, 1U);
  assert(!safety_tx_hook(&op_st));  // captured as Hybrid template
  assert(safety.tl.hud[3].valid == 1U);

  // Native idle carrier arrives 20 ms later with counter=9 -> substituted with +1.0 deg, counter=9
  timer_cnt += 20000U;
  CANPacket_t nat1 = make_steer(2U, 0, 0U, 9U);
  assert(safety_fwd_hook_pkt(2, &nat1) == 0);
  assert((nat1.data[2] >> 6) == 1U);
  assert((nat1.data[2] & 0x0FU) == 9U);
  assert(nat1.data[3] == sum_ck(nat1.data, 4U, 0x8CU));
  check_sync();

  // Another native carrier 40 ms after capture (within 60 ms hold) -> still substituted, counter=10
  timer_cnt += 20000U;
  CANPacket_t nat2 = make_steer(2U, 0, 0U, 10U);
  assert(safety_fwd_hook_pkt(2, &nat2) == 0);
  assert((nat2.data[2] >> 6) == 1U);
  assert((nat2.data[2] & 0x0FU) == 10U);
  check_sync();

  // Native carrier 65 ms after capture (past 60 ms hold) -> fails open to native idle (type=0)
  timer_cnt += 25000U;
  CANPacket_t nat3 = make_steer(2U, 0, 0U, 11U);
  CANPacket_t nat3_orig = nat3;
  assert(safety_fwd_hook_pkt(2, &nat3) == 0);
  assert(memcmp(nat3.data, nat3_orig.data, 4U) == 0);
  check_sync();

  // safety_tick verifies full byte-wise SafetyCopy equality
  safety_tick();
  check_sync();
  puts("Hybrid steering substitution, 60 ms hold, fail-open expiry and safety_tick sync passed");
}

static void test_v0112_steering_envelope(void) {
  // 1) Highway speed (20 m/s -> fudged_speed = 19 m/s): 4.0 m/s^2 (+roll) & 5.0 m/s^3 (+roll)
  //    caps at ~0.95 deg/frame and ~38.95 deg. Also verify ESP_B (0x155) ignores data[4] checksum.
  assert(set_safety_hooks(SAFETY_TESLA_LEGACY, 1U | 16U) == 0);
  timer_cnt = 100000U;
  SAFETY_SET(controls_allowed, true);
  // 72.00 kph = 20.0 m/s -> raw_kph = 7200 = 0x1c20 (data[5]=0x1c, data[6]=0x20); put 0xFF in data[4] checksum
  CANPacket_t esp_hi = {.addr = 0x155U, .bus = 0U, .data_len_code = 8, .data = {[4] = 0xFFU, [5] = 0x1CU, [6] = 0x20U}};
  for (int i = 0; i < 6; i++) {
    timer_cnt += 20000U;
    assert(safety_rx_hook(&esp_hi));
  }
  assert(safety.vehicle_speed.min == 20000 && safety.vehicle_speed.max == 20000);
  check_sync();

  // Ramp smoothly to +36.0 deg in +0.8 deg steps -> allowed
  int angle = 0;
  for (uint8_t c = 1U; angle < 360; c = (uint8_t)((c + 1U) & 0x0FU)) {
    timer_cnt += 20000U;
    angle = (angle + 8 > 360) ? 360 : (angle + 8);
    CANPacket_t ramp = make_steer(0U, angle, 1U, c);
    assert(safety_tx_hook(&ramp));
  }
  check_sync();

  // Step past highway ~38.95 deg accel cap (+40.0 deg) -> rejected
  timer_cnt += 20000U;
  CANPacket_t over_hi_accel = make_steer(0U, 400, 1U, 3U);
  assert(!safety_tx_hook(&over_hi_accel));
  check_sync();

  // Excessive highway jerk step (+1.5 deg from 0 after reset) -> rejected
  timer_cnt += 20000U;
  CANPacket_t over_hi_jerk = make_steer(0U, 15, 1U, 4U);
  assert(!safety_tx_hook(&over_hi_jerk));
  check_sync();

  // 2) Low-speed urban bend (8 m/s -> fudged_speed = 7 m/s): boosted 5.5 m/s^2 (+roll) & 7.0 m/s^3 (+roll)
  //    caps at ~8.10 deg/frame and ~324.9 deg (vs old ~244.8 deg at 4.0 m/s^2).
  // 28.80 kph = 8.0 m/s -> raw_kph = 2880 = 0x0b40 (data[5]=0x0b, data[6]=0x40)
  CANPacket_t esp_lo = {.addr = 0x155U, .bus = 0U, .data_len_code = 8, .data = {[4] = 0xAAU, [5] = 0x0BU, [6] = 0x40U}};
  for (int i = 0; i < 6; i++) {
    timer_cnt += 20000U;
    assert(safety_rx_hook(&esp_lo));
  }
  assert(safety.vehicle_speed.min == 8000 && safety.vehicle_speed.max == 8000);
  check_sync();

  // Ramp smoothly to +300.0 deg in +7.5 deg steps -> allowed
  angle = 0;
  for (uint8_t c = 5U; angle < 3000; c = (uint8_t)((c + 1U) & 0x0FU)) {
    timer_cnt += 20000U;
    angle = (angle + 75 > 3000) ? 3000 : (angle + 75);
    CANPacket_t ramp = make_steer(0U, angle, 1U, c);
    assert(safety_tx_hook(&ramp));
  }
  check_sync();

  // Step past low-speed ~324.9 deg accel cap (+330.0 deg) -> rejected
  timer_cnt += 20000U;
  CANPacket_t over_lo_accel = make_steer(0U, 3300, 1U, 9U);
  assert(!safety_tx_hook(&over_lo_accel));
  check_sync();
  puts("Live steering envelope (5.5->4.0 m/s^2 accel, 7.0->5.0 m/s^3 jerk) and ESP_B speed decode passed");
}

static void test_hybrid_brake_lateral_only(void) {
  // Verify holding physical brake while moving in active Hybrid keeps controls_allowed=true
  // (preventing 2s controlsMismatch in selfdrived) while get_longitudinal_allowed() stays false,
  // and still drops controls_allowed immediately if 0x659 goes stale (>150ms) or stock AEB fires.
  for (int ext = 0; ext <= 1; ext++) {
    const uint16_t param = (uint16_t)(1U | (ext ? 4U : 0U) | 16U | 64U | 128U);
    assert(set_safety_hooks(SAFETY_TESLA_LEGACY, param) == 0);
    timer_cnt = 100000U;

    // 1. Activate Hybrid mode + fresh 0x659 heartbeat + engage via stalk MAIN
    CANPacket_t c659 = {.addr = 0x659U, .bus = 0U, .data_len_code = 8, .data = {[5] = 0x42U}};
    assert(!safety_tx_hook(&c659));
    assert(safety.controls_allowed);
    check_sync();

    // 2. Car is moving and physical brake (0x20A main / 0x1F8 external, both in rx_checks) is pressed
    const uint32_t id_brake = ext ? 0x1F8U : 0x20AU;
    SAFETY_SET(vehicle_moving, true);
    assert(safety.vehicle_moving);

    // Hold brake for 2.5 seconds (> selfdrived's 2.0s mismatch_counter threshold) with 100ms 0x659 heartbeats
    CANPacket_t c659_hb = {.addr = 0x659U, .bus = 0U, .data_len_code = 8, .data = {[5] = 0x40U}};
    CANPacket_t brake_on = {.addr = id_brake, .bus = 0U, .data_len_code = 8, .data = {[0] = (2U << 2)}};
    for (int i = 0; i < 25; i++) {
      timer_cnt += 100000U;
      assert(!safety_tx_hook(&c659_hb));
      assert(safety_rx_hook(&brake_on));
      assert(safety.controls_allowed);
      assert(safety.tl.brake_lateral_only);
      assert(!get_longitudinal_allowed());
    }
    check_sync();

    // 3. Stale 0x659 (>150ms) while brake held -> must fail closed and drop controls_allowed
    timer_cnt += 200000U;
    assert(safety_rx_hook(&brake_on));
    assert(!safety.controls_allowed);
    assert(!safety.tl.brake_lateral_only);
    check_sync();

    // 4. Cancel then re-engage, hold brake, then real stock AEB (aeb_event=1) -> must drop controls_allowed
    CANPacket_t brake_off = {.addr = id_brake, .bus = 0U, .data_len_code = 8, .data = {[0] = 0U}};
    CANPacket_t c659_cancel = {.addr = 0x659U, .bus = 0U, .data_len_code = 8, .data = {[5] = 0x41U}};
    timer_cnt += 20000U;
    assert(safety_rx_hook(&brake_off));
    assert(!safety_tx_hook(&c659_cancel));
    timer_cnt += 20000U;
    assert(!safety_tx_hook(&c659));
    assert(safety.controls_allowed);
    timer_cnt += 20000U;
    assert(safety_rx_hook(&brake_on));
    assert(safety.controls_allowed);
    const uint32_t das_addr = ext ? 0x2BFU : 0x2B9U;
    CANPacket_t aeb = make_das_control(das_addr, 2U, 4U, 1U, 1U, 288U, 375U, 511U, 0U);
    timer_cnt += 20000U;
    assert(safety_rx_hook(&aeb));
    assert(!safety.controls_allowed);
    check_sync();
  }
  puts("Hybrid brake_lateral_only (2.5s brake hold, longitudinal lockout, stale-0x659 and AEB fail-closed) passed");
}

int main(void) {
  test_non_hybrid_native_dispatch();
  test_hybrid_standby_and_v229_both_pandas();
  test_hybrid_steering_and_hold();
  test_v0112_steering_envelope();
  test_hybrid_brake_lateral_only();
  return 0;
}
