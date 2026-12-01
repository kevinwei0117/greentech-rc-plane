import os
import sys, numpy as np, manifold3d as m3
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from islands2 import load
T = './'
DEPTH, THK, STEP, END, SKIN = 6.0, 1.6, 0.4, 12.0, 0.6
def save(M, p):
    m = M.to_mesh(); v = np.asarray(m.vert_properties)[:, :3]; t = np.asarray(m.tri_verts)
    tri = v[t].astype('<f4'); n = np.zeros((len(t), 3), '<f4')
    rec = np.zeros(len(t), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])); rec['n'] = n; rec['v'] = tri.reshape(-1, 9)
    with open(p, 'wb') as f: f.write(b'GreenTech hatch ribs'.ljust(80, b' ')); f.write(np.uint32(len(t)).tobytes()); f.write(rec.tobytes())
def rect(x0, x1, y0, y1): return m3.CrossSection.square([x1 - x0, y1 - y0]).translate([x0, y0])
def build(name):
    H = load(T + name + '.stl'); b = H.bounding_box(); z0, z1 = b[2] + END, b[5] - END
    hw = min(-b[0], b[3]); xr = round(0.3 * hw, 1); xo = round(0.62 * hw, 1)
    # crown side: at x~0, is the skin at +y or -y?
    mid = H.slice((b[2] + b[5]) / 2); ys = [p.bounds() for p in mid.decompose()]
    strip = mid ^ rect(-1, 1, b[1] - 5, b[4] + 5); cb = strip.bounds(); crown = '+y' if abs(cb[3] - b[4]) < abs(cb[1] - b[1]) else '-y'
    slabs = []
    chev = list(np.arange(z0 + xr + 4, z1 - 2, 28.0))  # chevron peak heights (print z)
    for z in np.arange(z0, z1, STEP):
        zc = z + STEP / 2; A = H.slice(zc)
        if A.area() < 1: continue
        hull = A.hull()
        dl = min(DEPTH, zc - z0, z1 - zc)  # 45-degree taper at both ends
        tools = []
        if dl > 0.2:
            band = A.offset(dl, m3.JoinType.Round) ^ hull
            for xc in (-xo, -xr, xr, xo): tools.append(band ^ rect(xc - THK / 2, xc + THK / 2, b[1] - 5, b[4] + 5))
        bandF = A.offset(max(dl, 0.3), m3.JoinType.Round) ^ hull
        w = THK * 2 ** 0.5
        for c in chev:
            if c - xr <= zc <= c:
                u = zc - (c - xr)  # 0..xr
                for xc in (-xr + u, xr - u): tools.append(bandF ^ rect(xc - w / 2, xc + w / 2, b[1] - 5, b[4] + 5))
            g = xo - xr
            if c - g <= zc <= c:  # outer legs: from the outer rib up to the inner rib at 45 degrees
                u = zc - (c - g)
                for xc in (-xo + u, xo - u): tools.append(bandF ^ rect(xc - w / 2, xc + w / 2, b[1] - 5, b[4] + 5))
        # extra skin thickness on the crown (inside only, 12 mm clear of the ends)
        tools.append(A.offset(SKIN, m3.JoinType.Round) ^ hull)
        if not tools: continue
        # keep ribs on the crown half only (inner side of the top skin)
        half = rect(-hw, hw, 0, b[4] + 5) if crown == '+y' else rect(-hw, hw, b[1] - 5, 0)
        sec = m3.CrossSection.batch_boolean(tools, m3.OpType.Add) ^ half
        if sec.area() < 0.01: continue
        slabs.append(m3.Manifold.extrude(sec, STEP + 0.02).translate([0, 0, z - 0.01]))
    R = m3.Manifold.batch_boolean(slabs, m3.OpType.Add)
    N = H + R
    return H, R, N, dict(xo=xo, xr=xr, crown=crown, chev=len(chev))
if __name__ == '__main__':
    for nm in ['06 Canopy hatch', '07 Battery hatch']:
        H, R, N, info = build(nm)
        print(nm, info, 'rib vol %.2f cm3' % (R.volume() / 1000), 'components', len(N.decompose()), [round(p.volume() / 1000, 2) for p in N.decompose()])
        save(N, nm + ' RIBS.stl'); save(R, nm + ' ribs_only.stl')
