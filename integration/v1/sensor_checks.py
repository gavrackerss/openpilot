"""No physical inputs or detector. Feed decoded synthetic Tesla packets into the patched classes."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
from pathlib import Path
import math
from opendbc.car.tesla.carstate import CarState, Bus, CV
from opendbc.car.tesla.radar_interface import RadarInterface

for map_value,units,das_mph,expected,source in [
    (50,0,15,50*CV.MPH_TO_MS,'tesla_map'),
    (80,1,15,80*CV.KPH_TO_MS,'tesla_map'),
    (0,0,30,30*CV.MPH_TO_MS,'das_fallback'),
    (0,0,0,0.,'none')]:
  cs=object.__new__(CarState)
  cs._tinkla=NS(adjust_acc_with_speed_limit=False)
  cs._param_frame=101
  cs._xnor_manual_speed_limit_last_read_frame=-1
  values=dict(VisionSpeedLimitDetection=True, VisionSpeedLimit=5., VisionSpeedLimitConfidence=1.,
              VisionSpeedLimitTimestamp=1000., VisionSpeedLimitCandidate=3.,
              VisionSpeedLimitCandidateConfidence=1., VisionSpeedLimitCandidateTimestamp=1000.)
  cs._manual_speed_limit_params=NS(get=Mock(side_effect=values.get))
  parsers={Bus.party:NS(vl={}), Bus.ap_party:NS(vl={
    'UI_gpsVehicleSpeed':{'UI_mppSpeedLimit':map_value,'UI_mapSpeedLimitUnits':units},
    'DAS_status2':{'DAS_accSpeedLimit':das_mph}})}
  for mph in (40,50,60,70,0,99):
    cs._param_frame+=20
    values['XNORManualSpeedLimitMph']=mph
    cs._update_speed_limit(parsers)
    manual = mph in (40,50,60,70)
    assert math.isclose(cs.speed_limit_ms,mph*CV.MPH_TO_MS if manual else expected)
    assert cs._xnor_speed_limit_source == ('manual_ui' if manual else source)
  assert all(call.args == ('XNORManualSpeedLimitMph',) for call in cs._manual_speed_limit_params.get.call_args_list)
assert not hasattr(CarState,'_get_vision_speed_limit_ms')
assert not hasattr(CarState,'_get_latched_vision_lower_candidate_ms')
ui=(Path(__file__).resolve().parents[2]/'openpilot/selfdrive/ui/layouts/settings/tesla.py').read_text()
assert 'VisionSpeedLimitDetection' not in ui
print('Retired UK camera inputs ignored; Tesla map in both units, DAS fallback, second bus and manual return passed')

r=object.__new__(RadarInterface)
r.bosch_radar=True
r.num_points=1
r.pts={}
r.track_id=1
a=dict(Index=1,Tracked=True,LongDist=50.,LatDist=-.3,LongSpeed=-2.,LongAccel=-1.,ProbExist=90.,Meas=True)
b=dict(Index2=1,LatSpeed=.1)
status=dict(RADC_HWFail=False)
rcp=NS(can_valid=True,vl=dict(TeslaRadarSguInfo=status,RadarPoint0_A=a,RadarPoint0_B=b))
def update():
  return r._update(rcp,set())
for distance,prob,valid in [(0.,90.,False),(10.,49.9,False),(250.,50.,True),(251.,99.,False),(10.,90.,True)]:
  a.update(LongDist=distance,ProbExist=prob)
  result=update()
  assert bool(result.points)==valid
  if valid:
    assert result.points[0].dRel==distance and abs(result.points[0].yRel+.3)<1e-5
a['Tracked']=False
assert not update().points
a['Tracked']=True
b['Index2']=2
assert not update().points
status['RADC_HWFail']=True
rcp.can_valid=False
result=update()
assert result.errors.radarFault and result.errors.canError
print('Bosch range and probability limits, track removal, index mismatch, SGU fault and CAN error passed')
