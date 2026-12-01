"""Mountains round a flat map (maps/.venv), from build.py: the world no longer ends in a
flat apron and the void (maps.json "backdrop", opt-in per map; other maps build as before).

  flat band   FLAT m beyond the map's bounds stay the ground.py apron (the ring road's
              verge, the edge trees); the apron is cut there (ground.Ground.apron_clip)
  foothills   from the band the ground rises over RISE m (smoothstep) to ridges of
              HMIN..HMAX m: ridged fractal value noise (seeded) on top of a height that
              grows with distance, so nearer hills sit in front of higher far ranges
  extent      EXTENT m beyond the band; a 12.5 m grid out to 600 m, 25 m beyond, aligned to
              the band's rectangle so its inner edge meets the apron exactly (no overlap,
              no z-fighting, no gap)
  look        one painted colour map (~1 m a pixel) from height and slope: cedar forest,
              broadleaf higher, sasa scrub near the crests, rock and scree on the high
              ranges and steep faces, noise-jittered zone lines, haze with distance

Kind "Terrain_Mountains" (CARLA tag Terrain, with collision); nav_obj.py takes only road /
pavement kinds, so walkers never spawn on it. 8 sector objects (~3 k triangles each).
Options (maps.json "backdrop"): {"mountains": true, "flat": 60, "rise": 350,
"height": [60, 750], "extent": 1600, "seed": 3}.

平坦な地図の周囲の山並み（地図の外が虚空に見えないように）。森の斜面、遠景は青み。
"""
import math
import os

import numpy as np
from PIL import Image

from mesh import Mesh

FLAT, RISE, HMIN, HMAX, EXTENT, SEED = 60.0, 300.0, 60.0, 750.0, 1600.0, 3
FAR = 700.0              # beyond this distance from the band: the hazy material / 遠景の材質
BASE_Z = 0.14            # ground.BASE_Z: the apron's height, the foot of the hills / 外周地面の高さ

MATERIALS = {
    # one colour map over the whole backdrop, painted from height and slope (write_textures)
    # 背景全体に 1 枚の色地図（高さと傾斜から塗る）
    "mtn_terrain": ("mtn_terrain", None, 0.92, 0.0, True),
}
TEX_N = 4096             # colour map pixels a side (~1 m a pixel) / 色地図の解像度


class ValueNoise(object):
    """Smooth 2-D value noise on a seeded lattice. / 格子値ノイズ"""
    def __init__(self, seed, size=256):
        self.g = np.random.default_rng(seed).random((size, size))
        self.n = size

    def __call__(self, x, y):
        n = self.n
        x0, y0 = np.floor(x).astype(np.int64), np.floor(y).astype(np.int64)
        fx, fy = x - x0, y - y0
        sx, sy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)
        g = self.g
        a, b = g[x0 % n, y0 % n], g[(x0 + 1) % n, y0 % n]
        c, d = g[x0 % n, (y0 + 1) % n], g[(x0 + 1) % n, (y0 + 1) % n]
        return (a + (b - a) * sx) * (1 - sy) + (c + (d - c) * sx) * sy


class Mountains(object):
    def __init__(self, meta, opts=None):
        o = dict(opts or {})
        self.flat = float(o.get("flat", FLAT))
        self.rise = float(o.get("rise", RISE))
        self.hmin, self.hmax = (float(v) for v in o.get("height", (HMIN, HMAX)))
        self.extent = float(o.get("extent", EXTENT))
        self.noise = ValueNoise(int(o.get("seed", SEED)))
        self.bx = float(meta["half_x"]) + self.flat     # the band's rectangle / 平坦帯の外縁
        self.by = float(meta["half_y"]) + self.flat

    def inner(self):
        """The apron is kept inside this (ground.Ground.apron_clip). / 外周地面の範囲"""
        from shapely.geometry import box
        return box(-self.bx, -self.by, self.bx, self.by)

    def dist(self, x, y):
        """Distance outside the band's rectangle (round at the corners). / 平坦帯からの距離"""
        dx = np.maximum(np.abs(x) - self.bx, 0.0)
        dy = np.maximum(np.abs(y) - self.by, 0.0)
        return np.hypot(dx, dy)

    def height(self, x, y):
        d = self.dist(x, y)
        t = np.clip(d / self.rise, 0.0, 1.0)
        ramp = t * t * (3 - 2 * t)
        # ridged fractal noise: sharp crests, rounded valleys / 尾根の立つフラクタル
        r, amp, f, tot = 0.0, 1.0, 1.0 / 520.0, 0.0
        for k in range(4):
            n = self.noise(x * f + 17.3 * k, y * f - 9.1 * k)
            r = r + amp * (1.0 - np.abs(2.0 * n - 1.0)) ** 1.15   # rounded massifs, not Alpine teeth / 丸みのある山塊
            tot += amp
            amp *= 0.42
            f *= 2.1
        r /= tot
        # farther ranges stand higher behind the foothills / 遠くほど高い山並み
        far = np.clip(d / self.extent, 0.0, 1.0)
        # near foothills low (~180 m), the high rocky ranges only far out: a 750 m wall right
        # behind the town looked fake / 手前は低い丘、高い岩山は遠くだけ
        grow = 0.12 + 0.88 * far ** 1.3
        h = self.hmin + (self.hmax - self.hmin) * grow * r * (0.8 + 0.4 * far) / 1.2
        return BASE_Z + ramp * h

    def frame(self):
        """The colour map's square in map metres: x0, y0, width, height. / 色地図の範囲"""
        ex, ey = self.bx + self.extent, self.by + self.extent
        return -ex, -ey, 2 * ex, 2 * ey

    def uv(self, x, y):
        x0, y0, w, h = self.frame()
        return ((x - x0) / w, (y - y0) / h)

    def write_textures(self, tex_dir):
        """The colour map, painted per pixel from the height field (TEX_N px, ~1 m):
        cedar / cypress forest below, lighter mixed broadleaf higher, an olive sasa / scrub
        band near the crests, bare rock and pale scree on the high ranges and on steep faces
        (strata and cracks from ridged noise), every boundary jittered by noise so the zones
        blend; aerial perspective painted in with distance from the map. Drawn here.
        高さ・傾斜から色地図を描く: 杉檜林→広葉樹→笹原→岩・ガレ、境界は揺らぎ、遠景は霞。"""
        from scipy import ndimage
        x0, y0, w, h = self.frame()
        n, nc = TEX_N, TEX_N // 2
        # height and slope on a coarse grid, then up to the full map / 粗い格子で高さ・傾斜
        xc = x0 + (np.arange(nc) + 0.5) * w / nc
        yc = y0 + h - (np.arange(nc) + 0.5) * h / nc        # image rows run north to south / 行は北から
        Xc, Yc = np.meshgrid(xc, yc)
        Zc = self.height(Xc, Yc)
        gy, gx = np.gradient(Zc, -h / nc, w / nc)
        # slope over ~20 m: small bumps are no cliffs / 傾斜は約 20 m で（小さな凹凸は崖ではない）
        slope = ndimage.gaussian_filter(np.degrees(np.arctan(np.hypot(gx, gy))), 5.0)
        # crests: how far a spot stands above the ground ~100 m round it (rock shows on the
        # exposed ridgelines, forest runs up the valleys) / 尾根: 周囲より高い所に岩が出る
        crest = Zc - ndimage.gaussian_filter(Zc, 50.0)
        Z = ndimage.zoom(Zc, n / nc, order=1)
        S = ndimage.zoom(slope, n / nc, order=1)
        C = ndimage.zoom(crest, n / nc, order=1)
        xf = x0 + (np.arange(n) + 0.5) * w / n
        yf = y0 + h - (np.arange(n) + 0.5) * h / n
        X, Y = np.meshgrid(xf, yf)
        D = self.dist(X, Y)
        fine = ValueNoise(91)

        def fbm(sc, oct_=3, off=0.0):
            v, a, f, t = 0.0, 1.0, 1.0 / sc, 0.0
            for k in range(oct_):
                v = v + a * fine(X * f + off + 31.7 * k, Y * f - off - 12.9 * k)
                t += a
                a *= 0.5
                f *= 2.0
            return v / t

        ss = lambda e0, e1, v: np.clip((v - e0) / (e1 - e0), 0.0, 1.0) ** 2 * (3 - 2 * np.clip((v - e0) / (e1 - e0), 0.0, 1.0))
        jit = (fbm(120.0) - 0.5) * 100.0                   # zone lines wander +-50 m / 境界の揺らぎ
        crowns = fbm(6.0, 2, 5.0)                          # tree crowns, ~3 m / 樹冠
        # forest: cedar dark, broadleaf lighter higher up and in patches / 森林
        cedar = np.array([20, 40, 23], np.float64)
        broad = np.array([52, 76, 38], np.float64)
        b_mix = np.clip(ss(180.0, 420.0, Z + jit) * 0.8 + (fbm(160.0, 2, 3.0) - 0.5) * 0.6, 0, 1)
        forest = cedar + (broad - cedar) * b_mix[..., None]
        forest = forest * (0.78 + 0.4 * crowns)[..., None]
        # sasa / scrub near the crests / 笹原・低木
        scrub = np.array([104, 108, 62], np.float64) * (0.85 + 0.3 * fbm(12.0, 2, 7.0))[..., None]
        w_scrub = ss(480.0, 580.0, Z + jit) * ss(-10.0, 8.0, C + jit * 0.1)   # on upper slopes, not in gullies / 谷は除く
        # rock: grey-brown, strata bands and dark cracks, pale scree below faces / 岩・ガレ
        strata = fbm(25.0, 2, 19.0)
        crack = 1.0 - np.abs(2.0 * fbm(30.0, 2, 11.0) - 1.0)
        rock = np.array([92, 86, 78], np.float64) + np.array([12, 6, -4], np.float64) * \
            (fbm(70.0, 2, 13.0) - 0.5)[..., None] * 4.0
        grain = fbm(2.5, 2, 23.0)                          # granular surface, no outlines / 粒状（輪郭線なし）
        rock = rock * (0.8 + 0.2 * strata + 0.15 * grain)[..., None] * (1.0 - 0.12 * crack)[..., None]
        scree = np.array([112, 106, 98], np.float64) * (0.9 + 0.2 * fbm(5.0, 2, 17.0))[..., None]
        w_rock = np.maximum.reduce([ss(725.0, 760.0, Z + jit * 0.3),                       # highest peaks / 最高部
                                    ss(28.0, 50.0, C + jit * 0.15) * ss(440.0, 550.0, Z),   # ridgelines / 尾根筋
                                    ss(45.0, 55.0, S) * ss(380.0, 480.0, Z)])               # cliffs / 崖
        w_scree = 0.6 * ss(12.0, 28.0, C + jit * 0.1) * ss(470.0, 560.0, Z) * (1.0 - w_rock)
        col = forest
        col = col + (scrub - col) * w_scrub[..., None]
        col = col + (scree - col) * w_scree[..., None]
        col = col + (rock - col) * w_rock[..., None]
        # aerial perspective: farther from the town, bluer and paler / 遠いほど青く淡く
        haze = np.array([112, 128, 142], np.float64)
        fog = np.clip((D - 350.0) / 1400.0, 0.0, 1.0)[..., None] * 0.3
        col = col + (haze - col) * fog
        Image.fromarray(col.clip(0, 255).astype(np.uint8)).save(os.path.join(tex_dir, "mtn_terrain.png"))
        self.stats = {"rock_%": float(100.0 * (w_rock > 0.5).mean()), "scrub_%": float(100.0 * (w_scrub > 0.5).mean()),
                      "zmax": float(Z.max())}
        return dict(MATERIALS)

    def axis(self, b):
        """Grid lines along one axis: the band's span plus 25 m (to 600 m) / 50 m steps out.
        / 軸方向の格子線"""
        inner = np.linspace(-b, b, max(2, int(math.ceil(2 * b / 12.5)) + 1))
        out, d = [], 0.0
        while d < self.extent:
            d += 12.5 if d < 600.0 else 25.0              # fine enough for smooth ridges / 尾根が角張らない細かさ
            out.append(min(d, self.extent))
        out = np.array(out)
        return np.concatenate([-(b + out[::-1]), inner, b + out])

    def meshes(self):
        """[(sector name, Mesh)]: 8 sectors round the map. / 8 方位の扇形ごとのメッシュ"""
        xs, ys = self.axis(self.bx), self.axis(self.by)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        Z = self.height(X, Y)
        # smooth normals from the height field / 高さ場からの法線
        gx = np.gradient(Z, xs, axis=0)
        gy = np.gradient(Z, ys, axis=1)
        N = np.stack([-gx, -gy, np.ones_like(Z)], -1)
        N /= np.linalg.norm(N, axis=-1, keepdims=True)
        out = {}
        nx, ny = len(xs), len(ys)
        for i in range(nx - 1):
            for j in range(ny - 1):
                cx, cy = 0.5 * (xs[i] + xs[i + 1]), 0.5 * (ys[j] + ys[j + 1])
                if abs(cx) < self.bx and abs(cy) < self.by:
                    continue                        # inside the band: the map and its apron / 地図側
                sec = int(((math.atan2(cy, cx) + math.pi) / (2 * math.pi)) * 8) % 8
                mat = "mtn_terrain"
                m = out.setdefault(sec, Mesh())
                q = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)]
                P = [(X[a, b], Y[a, b], Z[a, b]) for a, b in q]
                Nq = [N[a, b] for a, b in q]
                UV = [self.uv(p[0], p[1]) for p in P]
                m.tris(mat, P, Nq, UV, [0, 1, 2, 0, 2, 3])   # counter-clockwise from above: faces up / 上向き
        return [("%d" % k, m) for k, m in sorted(out.items())]


