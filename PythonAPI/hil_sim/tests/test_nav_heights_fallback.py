"""Nav height maps: a brain set to the 1 m grid (checkpoint JSON "heights": "1m", the default brain since 2026-12-01)
loads OitaKosen's 1 m grid, and falls back to a map's 2 m grid where no 1 m grid exists (no crash). No CARLA needed.
航法の高さ地図：1 m 格子の脳は OitaKosen では 1 m 格子を、1 m 格子の無い地図では 2 m 格子を使う（落ちない）。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from rl_delivery.env_nav import Heights, HERE  # noqa: E402


def main():
    a = Heights("OitaKosen", "1m")
    assert a.variant == "1m" and abs(a.c - 1.0) < 1e-6, (a.variant, a.c)
    b = Heights("OitaKosen")
    assert b.variant == "" and abs(b.c - 2.0) < 1e-6, (b.variant, b.c)
    maps = os.path.join(HERE, "maps")
    no_1m = [f[:-len("_heights.npz")] for f in sorted(os.listdir(maps))
             if f.endswith("_heights.npz") and not os.path.exists(os.path.join(maps, f.replace("_heights.npz", "_heights_1m.npz")))]
    for m in no_1m:
        h = Heights(m, "1m")
        assert h.variant == "" and abs(h.c - Heights(m).c) < 1e-6, (m, h.variant, h.c)
    print("OK: 1 m grid on OitaKosen, 2 m fallback on %s / 合格" % (", ".join(no_1m) or "(no other map)"))


if __name__ == "__main__":
    main()
