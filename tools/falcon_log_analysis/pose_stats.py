import sys, numpy as np, pandas as pd
from scipy.spatial.transform import Rotation as Rot
p = pd.read_csv(sys.argv[1]+'/pose_6dof.csv'); scratch=sys.argv[2]
N=len(p); DUR=102.2652; FR=379.995
print("rows", N, "valid frac", p.valid.mean(), "rows/whole-file-dur", N/DUR, "Hz")
q = p[['qw','qx','qy','qz']].values; print("|q| range", np.linalg.norm(q,axis=1).min(), np.linalg.norm(q,axis=1).max())
X = p[['x','y','z']].values
for c in 'xyz': print(c, "min %.3f max %.3f median %.3f" % (p[c].min(), p[c].max(), p[c].median()))
d = np.linalg.norm(X,axis=1); print("dist to map origin min %.3f p5 %.3f med %.3f p95 %.3f max %.3f" % (d.min(), *np.percentile(d,[5,50,95]), d.max()))
# relocalization gap: big jumps
dx = np.linalg.norm(np.diff(X,axis=0),axis=1)
big = np.argsort(dx)[-5:][::-1]
print("largest step jumps (row idx, m):", [(int(i+1), round(float(dx[i]),3)) for i in big])
print("step size pct 50/99/99.9 (mm):", (np.percentile(dx,[50,99,99.9])*1e3).round(3))
# variances
sd = np.sqrt(p[['var_x','var_y','var_z']].values)*100; sa = np.degrees(np.sqrt(p[['var_h','var_p','var_r']].values))
print("pos sigma cm median", np.median(sd,0).round(2), "p95", np.percentile(sd,95,0).round(2), "max", sd.max(0).round(1))
print("att sigma deg median", np.median(sa,0).round(3), "p95", np.percentile(sa,95,0).round(3))
v = p[['var_x','var_y','var_z','var_h','var_p','var_r']].values*65536
print("variances are integer multiples of 2^-16:", np.allclose(v, np.round(v), atol=0.02), "; distinct var_h levels (first 6):", sorted(np.unique(np.round(v[:,3])))[:6])
print("att sigma levels deg: sqrt(k*2^-16) k=1..4:", [round(np.degrees(np.sqrt(k/65536)),3) for k in range(1,5)])
for c,k in zip(['var_h','var_p','var_r'],[3,4,5]):
    vc = pd.Series(np.round(v[:,k]).astype(int)).value_counts(normalize=True).head(4).round(3).to_dict(); print("  ", c, "most common k:", vc)
# euler
R = Rot.from_quat(q[:,[1,2,3,0]])
boresight = R.as_matrix()[:,:,1]   # sensor +y in map
tilt = np.degrees(np.arccos(np.clip(boresight[:,1],-1,1)))
print("boresight tilt from map +y (deg): min %.1f med %.1f max %.1f" % (tilt.min(), np.median(tilt), tilt.max()))
eul = np.degrees(np.unwrap(np.radians(R.as_euler('YXZ')),axis=0))
for nm,i in zip(['about map-y (heading)','about x (pitch)','about z (roll)'],range(3)):
    print("  euler YXZ intrinsic", nm, "min %.1f max %.1f" % (eul[:,i].min(), eul[:,i].max()))
# jitter
for c in range(3):
    pass
fd = np.diff(X,axis=0); print("pos first-diff std (mm)", (fd.std(0)*1e3).round(3), " /sqrt2 ->", (fd.std(0)/np.sqrt(2)*1e3).round(3))
# exclude jump rows
mask = dx < 0.02
print("pos first-diff std excl jumps (mm)", (fd[mask].std(0)*1e3).round(3))
for w in (5,11,41):
    s = pd.DataFrame(X).rolling(w,center=True).mean().values
    res = X - s; print(f"pos resid std after centred MA w={w} ({w/FR*1e3:.0f} ms) mm:", (np.nanstd(res,0)*1e3).round(3))
# second difference (removes linear motion): std/sqrt(6) = white-noise sigma
sd2 = np.diff(X,2,axis=0); print("pos 2nd-diff std/sqrt6 (mm)", (sd2[mask[1:]&mask[:-1]].std(0)/np.sqrt(6)*1e3).round(3))
# attitude jitter via relative rotation between consecutive samples
rel = (R[:-1].inv()*R[1:]).as_rotvec(); print("att step (deg) std per axis", np.degrees(rel[mask].std(0)).round(4), "median |step|", np.degrees(np.median(np.linalg.norm(rel,axis=1))).round(4))
for w in (11,41):
    e = pd.DataFrame(np.unwrap(np.radians(R.as_euler('YXZ')),axis=0)).rolling(w,center=True).mean().values
    resid = np.unwrap(np.radians(R.as_euler('YXZ')),axis=0)-e; print(f"att resid std MA w={w} (deg)", np.degrees(np.nanstd(resid,0)).round(4))
np.save(scratch+'/csv_pose.npy', np.c_[X, q])
