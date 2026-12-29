"""Headless integration with real panel callbacks. No real Params writes or mapd traffic."""
import tempfile
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from openpilot.selfdrive.ui.layouts.settings import tesla, osm
from openpilot.selfdrive.ui.onroad import manual_speed_limit as signs

values = {}
config = NS(_params=NS(get_bool=lambda k: values.get(k,False), put_bool=values.__setitem__), _toggles={})
hybrid, unity = "TinklaHybridNativeAP", "TinklaAutopilotDisabled"
with patch.object(tesla, "toggle_item", side_effect=lambda *args, **kw: NS(action_item=Mock(), change=kw["callback"])):
  for key, other in ((hybrid,unity),(unity,hybrid)):
    tesla.TeslaLayout._toggle(config, key, "", key, other)
  for key, other in ((hybrid,unity),(unity,hybrid),(hybrid,unity)):
    config._toggles[key].change(True)
    assert values[key] and not values[other]
    config._toggles[other].action_item.set_state.assert_called_with(False)
print("Hybrid and Unity toggle exclusion passed")

with tempfile.TemporaryDirectory() as tmp:
  root = Path(tmp)
  menu = osm.OSMLayout._load_download_menu()
  assert menu['nation'] and menu['us_state']
  country = next(iter(menu['nation']))
  state = next(iter(menu['us_state']))
  with patch.multiple(osm, MAP_ROOT=root, SELECTION_PATH=root/'choice.json', OFFLINE_MAP_PATH=root/'offline', TMP_MAP_PATH=root/'tmp'):
    panel = NS(_path_state=osm.OSMLayout._path_state, _menu=menu, _country_code=country, _state_code=state, _last_storage_refresh=0)
    osm.OSMLayout._save_selection(panel)
    panel._country_code = panel._state_code = ''
    osm.OSMLayout._load_selection(panel)
    assert panel._country_code == country and panel._state_code == state
    panel._country_code = "US"
    assert osm.OSMLayout._download_location(panel) == f"us_state.{state}"
    panel._state_code = ""
    assert osm.OSMLayout._download_location(panel) == "nation.US"
    for d in ("offline","tmp","db","v1"):
      (root/d).mkdir()
      (root/d/'tile').write_bytes(b"1234")
    osm.OSMLayout._refresh_storage(panel, force=True)
    assert (panel._installed_bytes, panel._legacy_bytes, panel._tmp_files, panel._tmp_bytes) == (12,8,1,4)
    panel._pm = Mock()
    osm.OSMLayout._send_mapd(panel, osm.MAPD_DOWNLOAD, "nation.US")
    osm.OSMLayout._send_mapd(panel, osm.MAPD_CANCEL_DOWNLOAD)
    sent = [call.args[1].mapdIn for call in panel._pm.send.call_args_list]
    assert sent[0].str == 'nation.US' and sent[0].type.raw == 0 and sent[1].type.raw == 27
print("OSM persisted selection, legacy storage and serialized download/cancel commands passed")

from openpilot.selfdrive.ui.onroad import augmented_road_view as road_view
from openpilot.selfdrive.ui.onroad import manual_speed_limit_demo as demo_signs
from openpilot.system.ui.lib.application import MousePos

rects = [signs.rl.Rectangle(i * 100.0, 0.0, 80.0, 80.0) for i in range(len(signs.OPTIONS))]
centers = {val: MousePos(i * 100.0 + 40.0, 40.0) for i, (val, _) in enumerate(signs.OPTIONS)}
bar = NS(_is_tesla=lambda: True, _actual_set_mph=45, _pending=0, _pending_until=0,
         _button_rects=lambda: rects, _params=Mock())
ui = NS(engaged=True, sm={'carState': NS(cruiseState=NS(enabled=True))})
with patch.object(signs, 'ui_state', ui), patch.object(signs, 'time') as clock:
  tap = lambda speed: signs.ManualSpeedLimitBar._handle_mouse_release(bar, centers[speed])
  for target in (40, 50, 60, 70):
    clock.monotonic.return_value = 10.
    tap(target)
    clock.monotonic.return_value = 13.
    tap(target)
    bar._params.put.assert_not_called()
    clock.monotonic.return_value = 13.1
    tap(target)
    bar._params.put.assert_called_once_with(signs.PARAM, target)
    bar._params.put.reset_mock()
  ui.engaged = False
  tap(50)
  tap(50)
  bar._params.put.assert_not_called()
  tap(0)
  bar._params.put.assert_called_once_with(signs.PARAM, 0)

demo_row = NS(_allowed=lambda: True, _button_rects=lambda: rects, _demo=Mock())
demo_signs.SpeedSignDemoRow._handle_mouse_release(demo_row, centers[50])
demo_row._demo.tap.assert_called_once()
assert demo_row._demo.tap.call_args.args[0] == 50

clicks = []
arv = NS(_hud_renderer=NS(user_interacting=lambda: True), _click_callback=lambda: clicks.append(1))
road_view.AugmentedRoadView._handle_mouse_press(arv, centers[50])
assert not clicks
arv._hud_renderer = NS(user_interacting=lambda: False)
road_view.AugmentedRoadView._handle_mouse_press(arv, centers[50])
assert clicks == [1]
print("Onroad sign callbacks, real raylib_nb hit tests, timeout, engagement guard and immediate clear passed")

from openpilot.selfdrive.ui.onroad import hud_renderer as standard
from openpilot.selfdrive.ui.mici.onroad import hud_renderer as mici


class Messages(dict):
  recv_frame = {'carParams': 1}


car = NS(vCruiseCluster=105., vEgo=10., vEgoCluster=75., cruiseState=NS(speedCluster=0.))
cp = NS(brand="tesla")
msgs = Messages(carParams=cp, carState=car, selfdriveState=NS(enabled=False, personality='standard'))
view = NS(sm=msgs, received_since_started=lambda name: True, CP=cp, started=True)
for module in (standard, mici):
  hud = NS(_personality='', _engaged=False, set_speed=module.SET_SPEED_NA, v_ego_cluster_seen=False)
  with patch.object(module, 'ui_state', view):
    for metric in (True, False):
      view.is_metric = metric
      car.cruiseState.speedCluster = 0.
      module.HudRenderer._update_state(hud)
      assert not hud.is_cruise_set and abs(hud.speed - (36. if metric else 22.3694)) < .01
      car.cruiseState.speedCluster = 20.
      module.HudRenderer._update_state(hud)
      assert hud.is_cruise_set and abs(hud.set_speed - (72. if metric or module is mici else 44.7387)) < .01
with patch.object(mici, 'ui_state', view):
  mici_hud = NS(_manual_speed_limit_bar=NS(rect=mici.rl.Rectangle(100.0, 200.0, 500.0, 120.0)))
  assert mici.HudRenderer.manual_speed_limit_contains(mici_hud, MousePos(150.0, 250.0))
  assert not mici.HudRenderer.manual_speed_limit_contains(mici_hud, MousePos(10.0, 10.0))
print("Both Tesla HUDs used live ego speed, rejected a false 105 km/h set speed, and passed MousePos hit tests")
