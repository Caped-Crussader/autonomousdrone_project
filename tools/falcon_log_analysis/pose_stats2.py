import sys, numpy as np, pandas as pd
from scipy.spatial.transform import Rotation as Rot
p = pd.read_csv(sys.argv[1]+'/pose_6dof.csv')
q = p[['qw','qx','qy','qz']].values; R = Rot.from_quat(q[:,[1,2,3,0]]); X=p[['x','y','z']].values
M = R.as_matrix(); bs = M[:,:,1]; tilt = np.degrees(np.arccos(np.clip(bs[:,1],-1,1)))
print("tilt pct 1/50/99/99.9", np.percentile(tilt,[1,50,99,99.9]).round(1), "n>60deg", (tilt>60).sum(), "rows", np.where(tilt>60)[0][:10]+1)
eul = np.degrees(np.unwrap(R.as_euler('YXZ'),axis=0))
for nm,i in zip(['heading(about map y)','pitch(about x)','roll(about z)'],range(3)):
    print(" YXZ", nm, "min %.1f p1 %.1f med %.1f p99 %.1f max %.1f" % (eul[:,i].min(), *np.percentile(eul[:,i],[1,50,99]), eul[:,i].max()))
dx = np.linalg.norm(np.diff(X,axis=0),axis=1); mask = dx<0.02
for w in (5,11,41):
    e = pd.DataFrame(np.radians(eul)).rolling(w,center=True).mean().values
    print(f" att resid std MA w={w} (deg)", np.degrees(np.nanstd(np.radians(eul)-e,0)).round(4))
d2 = np.diff(np.radians(eul),2,axis=0); print(" att 2nd-diff std/sqrt6 (deg)", np.degrees(d2[mask[1:]&mask[:-1]].std(0)/np.sqrt(6)).round(4))
i=20202
cols=['x','y','z','var_x','var_y','var_z']
print(p.iloc[i-4:i+6][['idx']+cols].to_string())
sd = np.sqrt(p[['var_x','var_y','var_z']].values).max(1)
print("rows with max pos sigma > 20 cm:", np.where(sd>0.2)[0][:20]+1, (sd>0.2).sum())
print("first rows sigma", (sd[:5]*100).round(2))
for j in (32077,22956):
    print(p.iloc[j-2:j+3][['idx']+cols].to_string())
