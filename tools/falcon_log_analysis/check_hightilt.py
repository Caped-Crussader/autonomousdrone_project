import sys, numpy as np, pandas as pd
sys.path.insert(0, sys.argv[2])
from pnp_common import *
from scipy.spatial.transform import Rotation as Rot
rc = pd.read_csv(sys.argv[1]+'/rel_cb.csv'); rc = rc[(rc.beacon_id>0)&(rc.p_valid==1)]
R = Rot.from_quat(rc[['qx','qy','qz','qw']].values); rc['tilt']=np.degrees(np.arccos(np.clip(R.as_matrix()[:,1,1],-1,1)))
h = rc[rc.tilt>84]
print("callbacks with snapshot tilt>84:", h.n.nunique(), " mapped beacons per such callback:", h[h.beacon_id.isin(MAPPED)].groupby('n').size().value_counts().sort_index().to_dict())
out=[]; x0=None
for n,g in list(h.groupby('n'))[::5]:
    gm=g[g.beacon_id.isin(MAPPED)]
    if len(gm)<4: continue
    B=np.array([MAP[b] for b in gm.beacon_id]); res=solve(B,gm.x_angle.values,gm.z_angle.values,'tan',x0)
    if res is None: continue
    x0=res[0]; Rp=Rot.from_rotvec(x0[:3]); Rs=Rot.from_quat(g[['qx','qy','qz','qw']].values[0])
    out.append((g.tilt.iloc[0], np.degrees(np.arccos(np.clip(Rp.as_matrix()[1,1],-1,1))), np.degrees((Rs.inv()*Rp).magnitude()), res[1]*1e3, len(gm)))
o=np.array(out); print("n solved", len(o)); 
if len(o): print("snapshot tilt range %.1f-%.1f, PnP tilt range %.1f-%.1f, |dR| median %.2f max %.2f deg, rms mrad median %.2f" % (o[:,0].min(),o[:,0].max(),o[:,1].min(),o[:,1].max(),np.median(o[:,2]),o[:,2].max(),np.median(o[:,3])))
