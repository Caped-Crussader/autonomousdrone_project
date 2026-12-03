"""Compare SDK Pose6Dof (snapshot in RelativeAngle callback) with independent per-frame bearing-only PnP; distance-binned sigma; per-ID stats."""
import sys, numpy as np, pandas as pd
sys.path.insert(0, sys.argv[2])
from pnp_common import *
from scipy.spatial.transform import Rotation as Rot
rc = pd.read_csv(sys.argv[1]+'/rel_cb.csv'); rc = rc[rc.beacon_id>0]
pc = pd.read_csv(sys.argv[1]+'/pose_cb.csv')
dp=[]; da=[]; seq=[]; x0=None; last=None
groups = list(rc.groupby('n'))
for k,(n,g) in enumerate(groups):
    if k % 2: continue
    g = g[g.beacon_id.isin(MAPPED)]
    if len(g) < 6 or g.p_valid.iloc[0]!=1: continue
    B = np.array([MAP[b] for b in g.beacon_id]); 
    res = solve(B, g.x_angle.values, g.z_angle.values, 'tan', x0 if (last is not None and n-last<20) else None)
    if res is None or res[1] > 3e-3: continue
    x0=res[0]; last=n
    Rp = Rot.from_rotvec(x0[:3]); Rs = Rot.from_quat(g[['qx','qy','qz','qw']].values[0])
    dp.append(x0[3:] - g[['px','py','pz']].values[0]); da.append(np.degrees((Rs.inv()*Rp).magnitude())); seq.append((n, *x0[3:]))
dp=np.array(dp)*1e3; da=np.array(da); seq=np.array(seq)
print("frames compared", len(dp))
print("PnP - Pose6Dof position diff (mm): median", np.median(dp,0).round(1), " MAD-sigma", (1.4826*np.median(np.abs(dp-np.median(dp,0)),0)).round(1), " p95 |d|", np.percentile(np.linalg.norm(dp,axis=1),95).round(1))
print("PnP vs Pose6Dof rotation diff (deg): median", np.median(da).round(3), "p95", np.percentile(da,95).round(3))
# raw per-frame PnP jitter on consecutive solved frames (gap of 2 callbacks)
cons = np.where(np.diff(seq[:,0])==2)[0]
d2 = []
for i in cons:
    if i+1 < len(seq)-1 and seq[i+2,0]-seq[i+1,0]==2: d2.append(seq[i+2,1:]-2*seq[i+1,1:]+seq[i,1:])
d2=np.array(d2); print("raw PnP 2nd-diff noise est std/sqrt6 (mm):", (d2.std(0)/np.sqrt(6)*1e3).round(2), "n", len(d2))
# sigma vs distance
X = pc[['x','y','z']].values; dist=np.linalg.norm(X,axis=1); sd=np.sqrt(pc[['var_x','var_y','var_z']].values)*100
print("\nPose6Dof reported sigma (cm) vs sensor-to-origin distance:")
for lo,hi in ((0.6,1.2),(1.2,1.8),(1.8,2.4),(2.4,3.0)):
    m=(dist>=lo)&(dist<hi); print(f"  d [{lo},{hi}) rows {m.sum():6d} ({m.mean()*100:4.1f}%)  median sigma xyz {np.median(sd[m],0).round(2)}  height(-y) med {np.median(-X[m,1]):.2f}")
