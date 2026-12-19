"""No physical inputs or detector. Feed decoded synthetic Tesla packets into the patched classes."""
from types import SimpleNamespace as NS
from unittest.mock import patch
import math
from opendbc.car.tesla.carstate import CarState, Bus, CV
from opendbc.car.tesla.radar_interface import RadarInterface

for map_mph,sign,confidence,age,expected in [
    (50,40,.18,0,40),(50,40,.179,0,50),(50,40,1.,310,40),(50,40,.8,310.1,50),
    (50,40,.9,-1,50),(50,40,float('inf'),1,50),(50,40,float('nan'),1,50),
    (50,70,.9,1,50),(0,70,.9,1,0),(70,50,.9,1,50)]:
  cs=object.__new__(CarState)
  cs._tinkla=NS(vision_speed_limit=True,adjust_acc_with_speed_limit=False)
  cs._param_frame=101
  cs._vision_speed_limit_last_read_frame=cs._xnor_manual_speed_limit_last_read_frame=-1
  cs._vision_ignored_timestamp=0.
  values=dict(VisionSpeedLimit=sign*CV.MPH_TO_MS,VisionSpeedLimitConfidence=confidence,VisionSpeedLimitTimestamp=1000.-age)
  cs._vision_params=values
  cs._confirmed_vision_is_authoritative=lambda *_:True
  cs._get_latched_vision_lower_candidate_ms=lambda *_:0.
  parsers={Bus.party:NS(vl={}), Bus.ap_party:NS(vl={'UI_gpsVehicleSpeed':{'UI_mppSpeedLimit':map_mph}})}
  with patch('opendbc.car.tesla.carstate.time.monotonic',return_value=1000.):
    cs._update_speed_limit(parsers)
    assert math.isclose(cs.speed_limit_ms,expected*CV.MPH_TO_MS),(map_mph,sign,cs.speed_limit_ms)
    for mph in (40,50,60,70,0):
      cs._param_frame+=20
      values['XNORManualSpeedLimitMph']=mph
      cs._update_speed_limit(parsers)
      assert math.isclose(cs.speed_limit_ms,(mph or expected)*CV.MPH_TO_MS)
print('Camera input confidence, expiry, lower-only caps, second bus and manual return passed')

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
