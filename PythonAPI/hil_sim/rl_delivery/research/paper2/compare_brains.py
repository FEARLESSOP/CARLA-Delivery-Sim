"""Head-to-head of porter brains on identical trips (20-pedestrian world), for picking the
brain to keep. / 同一の試験でポーターのブレインを比較（採用するブレインを選ぶ）
  ../../carla-venv/bin/python -m rl_delivery.research.paper2.compare_brains <name>=<checkpoint.zip> ... [--rule]
"""
import json, os, sys, time
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")))
from rl_delivery.train import evaluate_porter
args = [a for a in sys.argv[1:] if "=" in a]
out = {}
for a in args:
    name, ck = a.split("=", 1)
    from sb3_contrib import RecurrentPPO
    m = RecurrentPPO.load(ck, device="cpu")
    out[name] = {"checkpoint": ck, "by_dist": {d: evaluate_porter(m, "OitaKosen", d, n=36, seed=4100) for d in (150, 300, 414)}}
    print(name, {d: (round(v["success"], 2), round(v["hit_pedestrian"], 2)) for d, v in out[name]["by_dist"].items()}, flush=True)
if "--rule" in sys.argv:
    out["rule"] = {"by_dist": {d: evaluate_porter(None, "OitaKosen", d, n=36, seed=4100, rule=True) for d in (150, 300, 414)}}
    print("rule", {d: round(v["success"], 2) for d, v in out["rule"]["by_dist"].items()}, flush=True)
p = os.path.join(os.path.dirname(__file__), "compare_%s_%s.json" % ("_".join(sorted(out)), time.strftime("%Y%m%d_%H%M")))
json.dump(out, open(p, "w"), indent=1, default=float)
print("wrote", p)
