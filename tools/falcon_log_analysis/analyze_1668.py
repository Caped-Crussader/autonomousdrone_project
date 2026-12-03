"""Triangulate unmapped beacon 1668 using per-frame bearing-only PnP on the 6 mapped beacons.
usage: python3 -I analyze_1668.py <relative_angles.csv> <scratch_dir> <step>"""
import sys, numpy as np, pickle
sys.path.insert(0, sys.argv[2])
from pnp_common import *
from scipy.spatial.transform import Rotation as Rot
MODEL='tan'; STEP=int(sys.argv[3]) if len(sys.argv)>3 else 4
r, frames = load_rel(sys.argv[1])
fis = sorted(frames)
out = []   # per frame records
x0 = None; prev_fi=None
targets_loo = [1664,1677,1665,1672,1671,1678]
for k,fi in enumerate(fis):
    f = frames[fi]
    mb = [b for b in MAPPED if b in f]
    if len(mb) < 5 or 1668 not in f: continue
    if k % STEP: continue
    B = np.array([MAP[b] for b in mb]); xa=np.array([f[b][0] for b in mb]); za=np.array([f[b][1] for b in mb])
    res = solve(B,xa,za,MODEL, x0 if (prev_fi is not None and fi-prev_fi<50) else None)
    if res is None: continue
    x0, rms = res; prev_fi = fi
    rec = dict(fi=fi, n=len(mb), p=x0.copy(), rms=rms)
    R = Rot.from_rotvec(x0[:3]).as_matrix()
    rec['d1668'] = R @ ray_from_angles(np.array(f[1668][0]), np.array(f[1668][1]), MODEL)
    rec['I1668'] = f[1668][2]; rec['W1668']=f[1668][3]
    # leave-one-out for mapped targets (needs >=5 remaining) on every 3rd selected frame
    if len(mb)==6 and (len(out)%3==0):
        loo={}
        for tb in targets_loo:
            mb2=[b for b in mb if b!=tb]
            B2=np.array([MAP[b] for b in mb2]); xa2=np.array([f[b][0] for b in mb2]); za2=np.array([f[b][1] for b in mb2])
            r2 = solve(B2,xa2,za2,MODEL,x0)
            if r2 is None: continue
            R2 = Rot.from_rotvec(r2[0][:3]).as_matrix()
            loo[tb]=(r2[0][3:].copy(), R2 @ ray_from_angles(np.array(f[tb][0]),np.array(f[tb][1]),MODEL), r2[1])
        rec['loo']=loo
    out.append(rec)
pickle.dump(out, open(sys.argv[2]+'/pnp_results.pkl','wb'))
print("frames solved", len(out))
