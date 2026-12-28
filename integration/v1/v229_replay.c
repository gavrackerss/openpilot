// Desktop only. Read standard Classic CAN records from stdin. No write interface.
#include <assert.h>
#include "opendbc/safety/tests/libsafety/safety.c"

static bool tesla_legacy_external_panda, tesla_legacy_op_hybrid_native_ap;
static bool tesla_legacy_op_autopilot_disabled, tesla_legacy_stock_aeb, tesla_legacy_stock_lkas;
static const bool tesla_legacy_has_ap_hw = true;
// Compare timing against identical 1.0 controls permissions, not the full old safety stack.
#define controls_allowed (safety.controls_allowed)
#include "reference.inc"
#undef controls_allowed

int main(int argc, char **argv) {
  assert(argc==2 && (atoi(argv[1])==0 || atoi(argv[1])==1));
  tesla_legacy_is_hw2 = true;
  tesla_legacy_external_panda = atoi(argv[1])==1;
  assert(set_safety_hooks(SAFETY_TESLA_LEGACY, tesla_legacy_external_panda ? 85 : 81)==0);
  uint32_t das = safety_setup.tesla_legacy_das_control_msg;
  unsigned char raw[16];
  size_t n;
  unsigned event = 0U;
  bool pending=false;
  uint32_t pending_send=0U;
  while ((n=fread(raw,1,sizeof(raw),stdin)) != 0U) {
    assert(n==sizeof(raw) && raw[7]<=8U && (raw[6]&0x7FU)<=2U);
    timer_cnt=tesla_legacy_get_u32_le(raw);
    CANPacket_t p={.addr=raw[4]+256U*raw[5],.bus=raw[6]&3U,.data_len_code=raw[7]};
    for (unsigned i=0; i<8U; ++i) p.data[i]=raw[8+i];
    if ((raw[6]&128U)!=0U) {
      assert(!safety_tx_hook(&p));
      if (p.bus==0 && GET_LEN(&p)==8U) {
        if (p.addr==0x659U) {
          uint8_t flags=p.data[5];
          tesla_legacy_op_autopilot_disabled=(flags&128U)!=0U;
          tesla_legacy_op_hybrid_native_ap=(flags&64U)!=0U;
          tesla_legacy_v229_request=(flags&8U)!=0U;
          tesla_legacy_v229_request_us=timer_cnt;
          if (!tesla_legacy_v229_request) tesla_legacy_v229_tmpl_valid=false;
        } else if (p.addr==das) {
          ++event;
          // Supersession invalidates the earlier side even if its peer
          // only reaches a carrier after this update.
          if (pending) printf("V %u %u\n",pending_send,timer_cnt-pending_send);
          pending=false;
          if (tesla_legacy_v229_selected()) tesla_legacy_v229_capture_das_control(&p);
        }
      }
    } else {
      bool valid=false;
      uint32_t dt=timer_cnt-safety.hybrid_arrival[1];
      int dest=safety_receive_packet(p.bus,&p,&valid);
      tesla_legacy_v229_observe_di_state(p.bus,&p);
      if (!tesla_legacy_external_panda && p.bus==2U && p.addr==0x488U) {
        tesla_legacy_stock_lkas=(p.data[2]>>6)!=0U;
      }
      if (p.bus==2U && p.addr==das && GET_LEN(&p)==8U) {
        CANPacket_t copy=p;
        tesla_legacy_stock_aeb=(p.data[2]&3U)==1U;
        bool prior=(p.data[2]&3U)==0U && tesla_legacy_v229_apply_das_control(&copy);
        bool current=valid && safety.hybrid_selected_op;
        if (tesla_legacy_stock_aeb) assert(!current && !prior);
        if (current) {
          assert(hybrid_sum(safety.hybrid_selected,false)==safety.hybrid_selected[7]);
          pending_send=safety.hybrid_long_us;
          pending=true;
        }
        if (prior) assert(hybrid_sum(copy.data,false)==copy.data[7]);
        printf("%u %u %u %u %u %u %u %u %u %u %d ",event,timer_cnt,dt,timer_cnt-safety.hybrid_long_us,
               timer_cnt-tesla_legacy_v229_tmpl_us,prior,current,hybrid_ready(),safety.gas_pressed,tesla_legacy_stock_aeb,dest);
        for (unsigned i=0; i<8U; ++i) printf("%02x",safety.hybrid_selected[i]);
        putchar('\n');
      }
    }
    if (pending && (!hybrid_long_ready() || (p.bus==2U && p.addr==das &&
        (!hybrid_frame_ok(&p,false) || (p.data[2]&3U)!=0U || (p.data[1]>>4)!=4U)))) {
      printf("V %u %u\n",pending_send,timer_cnt-pending_send);
      pending=false;
    }
    assert(safety_states_equal() && !safety_redundancy_fault);
  }
  assert(feof(stdin));
}
