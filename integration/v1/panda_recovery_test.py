"""Run the branch's C++ health observer against synthetic dual-Panda health samples."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2] / 'openpilot/selfdrive/pandad'
header = (root / 'pandad.h').read_text()
source = (root / 'panda_safety.cc').read_text()
observer = source[source.index('void PandaSafety::observePandaStates'):source.index('void PandaSafety::updateMultiplexingMode')]
stub = """
#include <cassert>
#include <cstdint>
#include <string>
#include <vector>
#define LOGW(...) ((void)0)
constexpr unsigned HEALTH_FLAG_HEARTBEAT_LOST = 4;
namespace cereal { namespace CarParams { enum class SafetyModel { SILENT, NO_OUTPUT, CONFIGURED }; } }
struct Params {};
struct Panda { bool healthy=true; bool comms_healthy() {return healthy;} };
struct health_t { unsigned safety_mode_pkt, flags_pkt, faults_pkt; };
"""
checks = """
int main() {
  using S = cereal::CarParams::SafetyModel;
  Panda internal, external;
  PandaSafety obs({&internal,&external});
  obs.safety_configured_=true;
  obs.expected_safety_models_={S::CONFIGURED,S::CONFIGURED};
  obs.expected_safety_params_={0,0};
  std::vector<health_t> samples={{2,0,0},{0,0,0}};
  auto tick=[&](bool engaged=false){obs.observePandaStates(true,engaged,samples);};
  for(int i=0;i<10;i++) tick(true);
  assert(obs.safety_configured_ && obs.recovery_healthy_samples_==0);
  for(int i=0;i<4;i++) tick();
  assert(obs.recovery_healthy_samples_==4);
  samples[0].flags_pkt=HEALTH_FLAG_HEARTBEAT_LOST;
  tick();
  assert(obs.safety_configured_ && obs.recovery_healthy_samples_==0);
  samples[0].flags_pkt=0;
  samples[1].faults_pkt=1;
  for(int i=0;i<8;i++) tick();
  assert(obs.safety_configured_ && obs.recovery_healthy_samples_==0);
  samples[1].faults_pkt=0;
  external.healthy=false;
  for(int i=0;i<8;i++) tick();
  assert(obs.safety_configured_ && obs.recovery_healthy_samples_==0);
  external.healthy=true;
  tick();
  obs.observePandaStates(false,false,samples);
  assert(!obs.recovery_pending_);
  samples[1].safety_mode_pkt=1;
  for(int i=0;i<4;i++) tick();
  assert(obs.safety_configured_);
  tick();
  assert(!obs.safety_configured_ && !obs.recovery_pending_);
}
"""
with tempfile.TemporaryDirectory() as d:
  binary = Path(d) / 'recovery'
  code = stub + header[header.index('class PandaSafety'):].replace('private:', 'public:') + observer + checks
  subprocess.run(['g++', '-std=c++17', '-x', 'c++', '-', '-o', str(binary)], input=code, text=True, check=True)
  subprocess.run([str(binary)], check=True)
print('Dual-Panda simulated recovery checks passed')
