"""Gamepad driving in the driving window (DualControl._parse_vehicle_pad) with a fake pad;
no CARLA server. / 運転ウィンドウのゲームパッド操作（偽パッド、CARLA 不要）。"""
import importlib.util, sys, os, types
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
H = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, H); os.chdir(H)
spec = importlib.util.spec_from_file_location("mc", os.path.join(H, "manual_control_steeringwheel G923.py"))
mc = importlib.util.module_from_spec(spec); spec.loader.exec_module(mc)
import carla
class Pad:
    def __init__(s): s.joy, s.ctl, s.ax, s.bt = object(), None, {}, {}
    def read(s): return dict(s.ax), dict(s.bt)
class V:
    def __init__(s): s.x = s.y = s.z = 0.0
class P:
    v = V()
    def get_velocity(s): return P.v
W = types.SimpleNamespace(player=P())
d = mc.DualControl.__new__(mc.DualControl)
d._pad, d._pad_prev, d._pad_active, d._pad_retry = Pad(), {}, False, 0
d._control = carla.VehicleControl(); d._steer_cache = 0.0; d._steer_clamp = 1.0
d._tuning = {"throttle_max": 1.0, "throttle_curve": 1.0, "brake_max": 1.0, "brake_curve": 1.0}
cams = []; d._do_action = lambda a, w: cams.append(a)
FAILS = []
def ok(c, m):
    print(("PASS " if c else "FAIL ") + m)
    if not c:
        FAILS.append(m)
ok(d._parse_vehicle_pad(W, 33) is False, "idle pad -> keyboard")
d._pad.ax = {"rt": 0.8}; d._parse_vehicle_pad(W, 33)
ok(abs(d._control.throttle - 0.8) < 1e-6 and d._control.gear == 1 and d._control.brake == 0, "RT throttle forward")
d._pad.ax = {"lt": 0.6}; P.v.x = 5.0; d._parse_vehicle_pad(W, 33)
ok(d._control.brake > 0.5 and d._control.gear == 1 and d._control.throttle == 0, "LT brakes while moving")
P.v.x = 0.0; d._parse_vehicle_pad(W, 33)
ok(d._control.gear == -1 and d._control.throttle > 0.5, "LT at stop -> reverse")
d._pad.ax = {"lx": 1.0}
for _ in range(20): d._parse_vehicle_pad(W, 33)
ok(abs(d._control.steer - 0.7) < 1e-3, "full stick steers to 0.7 (rate limited)")
d._pad.ax = {}; d._pad.bt = {"back": 1}; d._parse_vehicle_pad(W, 33)
ok(cams == ["camera_next"], "Back = next camera")
ok(d._control.throttle == 0 and d._control.steer == 0, "letting go releases pedals + centres")
ok(d._parse_vehicle_pad(W, 33) is False, "then keyboard again")
d._pad.bt = {"b": 1}; d._parse_vehicle_pad(W, 33); ok(d._control.hand_brake, "B handbrake")
sys.exit(1 if FAILS else 0)
