import sys, numpy as np
sys.path.insert(0, sys.argv[2])
from pnp_common import *
r, frames = load_rel(sys.argv[1])
full = [fi for fi,f in frames.items() if all(b in f for b in MAPPED)]
print("frames with all 6 mapped:", len(full), "with all 7:", sum(1 for fi in full if 1668 in frames[fi]))
rng = np.random.default_rng(0); sample = sorted(rng.choice(full, 200, replace=False))
for model in ('tan','azel','elaz'):
    for sx in (1,-1):
        for sz in (1,-1):
            rms=[]; ys=[]
            for fi in sample:
                f = frames[fi]; B = np.array([MAP[b] for b in MAPPED])
                xa = sx*np.array([f[b][0] for b in MAPPED]); za = sz*np.array([f[b][1] for b in MAPPED])
                res = solve(B,xa,za,model)
                if res is None: rms.append(np.nan); continue
                rms.append(res[1]); ys.append(res[0][4])
            rms=np.array(rms)
            print(f"{model:5s} sx={sx:+d} sz={sz:+d}  median rms {np.nanmedian(rms)*1e3:.3f} mrad  p90 {np.nanpercentile(rms,90)*1e3:.3f}  fails {np.isnan(rms).sum()} median y {np.median(ys):.3f}")
