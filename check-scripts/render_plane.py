"""Render the assembled GreenTech plane to PNG with a simple z-buffer (numpy + Pillow only).
Usage: python3 render_plane.py <folder with unrotated STLs> <output folder>
"""
import sys, os, glob, numpy as np
from PIL import Image, ImageDraw, ImageFont

COLORS = {  # first match wins
    'Aileron': (235, 140, 50), 'Elevator': (235, 140, 50), 'Rudder': (235, 140, 50),
    'Seed_door': (235, 140, 50), 'Mission_pod': (70, 120, 200), 'Motor_guard': (90, 90, 95),
    'key': (200, 70, 70), 'peg': (200, 70, 70), 'Servo_cover': (90, 90, 95),
    'hatch': (120, 185, 120), 'wing_': (232, 232, 226), 'tail_': (232, 232, 226), 'body_': (245, 245, 240),
}

def load(f):
    d = open(f, 'rb').read(); n = int.from_bytes(d[80:84], 'little')
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(np.float64)

def color_for(name):
    for k, c in COLORS.items():
        if k in name: return c
    return (220, 220, 220)

def load_parts(folder, explode=0.0):
    parts = []
    for f in sorted(glob.glob(os.path.join(folder, '*.stl'))):
        name = os.path.basename(f); T = load(f)
        if explode:
            c = T.reshape(-1, 3).mean(0)
            off = np.array([np.sign(c[0]) * min(abs(c[0]), 600) * 0.35, c[1] * 0.25, 0.0]) * explode
            if 'Mission_pod' in name or 'Seed_door' in name: off[2] -= 60 * explode
            if 'hatch' in name: off[2] += 50 * explode
            if 'Fin' in name or 'Rudder' in name: off[2] += 40 * explode
            T = T + off
        parts.append((name, T, color_for(name)))
    return parts

def look(el, az):
    el, az = np.radians(el), np.radians(az)
    f = np.array([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)])  # from target toward camera
    r = np.cross([0, 0, 1], f); r /= np.linalg.norm(r); u = np.cross(f, r)
    return np.stack([r, u, f])

def render(parts, out, el, az, W=1800, H=1200, title=None, sub=None, pad=0.08, ss=2):
    W0, H0 = W, H; W, H = W * ss, H * ss
    R = look(el, az)
    allV = np.concatenate([T.reshape(-1, 3) for _, T, _ in parts])
    P = allV @ R.T
    mn, mx = P.min(0), P.max(0)
    s = min(W * (1 - 2 * pad) / (mx[0] - mn[0]), H * (1 - 2 * pad - (0.08 if title else 0)) / (mx[1] - mn[1]))
    cx, cy = (mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2
    zb = np.full(H * W, -1e18); img = np.zeros((H * W, 3))
    light = np.array([0.35, 0.45, 0.82]); light /= np.linalg.norm(light)
    light2 = np.array([-0.6, -0.2, 0.3]); light2 /= np.linalg.norm(light2)
    for name, T, col in parts:
        V = T @ R.T
        n = np.cross(V[:, 1] - V[:, 0], V[:, 2] - V[:, 0]); n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        n[n[:, 2] < 0] *= -1  # face the camera
        sh = 0.30 + 0.62 * np.clip(n @ light, 0, 1) + 0.18 * np.clip(n @ light2, 0, 1) + 0.12 * n[:, 2] ** 8
        sx = (V[..., 0] - cx) * s + W / 2; sy = H / 2 - (V[..., 1] - cy) * s + (0.04 * H if title else 0)
        area = np.abs((sx[:, 1] - sx[:, 0]) * (sy[:, 2] - sy[:, 0]) - (sx[:, 2] - sx[:, 0]) * (sy[:, 1] - sy[:, 0])) / 2
        el_ = np.max([np.hypot(sx[:, i] - sx[:, j], sy[:, i] - sy[:, j]) for i, j in ((0, 1), (1, 2), (2, 0))], axis=0)
        k = np.clip(np.ceil(el_ / 1.2), 1, 400).astype(int)
        for kk in np.unique(k):
            idx = np.where(k == kk)[0]
            g = np.array([(i, j) for i in range(kk + 1) for j in range(kk + 1 - i)], float) / kk  # barycentric grid
            a, b = g[:, 0][None, :], g[:, 1][None, :]; c = 1 - a - b
            X = sx[idx, 0:1] * a + sx[idx, 1:2] * b + sx[idx, 2:3] * c
            Y = sy[idx, 0:1] * a + sy[idx, 1:2] * b + sy[idx, 2:3] * c
            Z = V[idx, 0, 2:3] * a + V[idx, 1, 2:3] * b + V[idx, 2, 2:3] * c
            S = np.broadcast_to(sh[idx][:, None], X.shape)
            xi0 = np.floor(X).astype(int).ravel(); yi0 = np.floor(Y).astype(int).ravel(); z0 = Z.ravel(); sv0 = S.ravel()
            xi = np.concatenate([xi0, xi0 + 1, xi0, xi0 + 1]); yi = np.concatenate([yi0, yi0, yi0 + 1, yi0 + 1])
            z = np.tile(z0, 4); sv = np.tile(sv0, 4)
            ok = (xi >= 0) & (xi < W) & (yi >= 0) & (yi < H)
            pix = yi[ok] * W + xi[ok]; z = z[ok]; sv = sv[ok]
            o = np.lexsort((-z, pix)); pix, z, sv = pix[o], z[o], sv[o]
            first = np.r_[True, pix[1:] != pix[:-1]]
            pix, z, sv = pix[first], z[first], sv[first]
            win = z > zb[pix]
            zb[pix[win]] = z[win]; img[pix[win]] = np.clip(np.array(col)[None, :] * sv[win][:, None], 0, 255)
    bg = np.zeros((H, W, 3))
    t = np.linspace(0, 1, H)[:, None]
    bg[:] = (np.array([250, 251, 253]) * (1 - t) + np.array([222, 228, 236]) * t)[:, None, :]
    hit = (zb > -1e17).reshape(H, W)
    im = bg.copy(); im[hit] = img.reshape(H, W, 3)[hit]
    # dark outline where depth jumps (silhouettes and part edges)
    Z = np.where(hit, zb.reshape(H, W), np.nan)
    edge = np.zeros((H, W), bool)
    for dy, dx in ((0, 1), (1, 0)):
        a = Z[:H - dy, :W - dx]; b = Z[dy:, dx:]
        e = (np.isnan(a) != np.isnan(b)) | (np.abs(np.nan_to_num(a) - np.nan_to_num(b)) > 4 + 0 * a)
        edge[:H - dy, :W - dx] |= e
    # drop isolated edge pixels (speckle): keep only edge pixels with >=2 edge neighbours
    nb = sum(np.roll(np.roll(edge, dy, 0), dx, 1) for dy in (-1, 0, 1) for dx in (-1, 0, 1)) - edge
    edge &= nb >= 2
    im[edge] = im[edge] * 0.4
    out_im = Image.fromarray(im.astype(np.uint8)).resize((W0, H0), Image.LANCZOS)
    if title:
        d = ImageDraw.Draw(out_im)
        try:
            f1 = ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial Bold.ttf', 44)
            f2 = ImageFont.truetype('/System/Library/Fonts/Supplemental/Arial.ttf', 26)
        except Exception:
            f1 = f2 = ImageFont.load_default()
        d.text((50, 36), title, fill=(25, 30, 40), font=f1)
        if sub: d.text((52, 94), sub, fill=(80, 88, 100), font=f2)
    out_im.save(out)
    print('saved', out)

if __name__ == '__main__':
    src, dst = sys.argv[1], sys.argv[2]; os.makedirs(dst, exist_ok=True)
    parts = load_parts(src)
    render(parts, os.path.join(dst, '1_assembled.png'), 28, -130, title='GreenTech RC plane (v7)',
           sub='1.36 m wingspan, 3D-printed in LW-PLA, designed in Onshape FeatureScript')
