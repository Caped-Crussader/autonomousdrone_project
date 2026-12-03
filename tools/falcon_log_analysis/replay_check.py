import sys, numpy as np, pandas as pd
raw, out = sys.argv[1], sys.argv[2]
pc = pd.read_csv(out+'/pose_cb.csv'); pv = pd.read_csv(raw+'/pose_6dof.csv')
cols=['x','y','z','qw','qx','qy','qz','var_x','var_y','var_z','var_h','var_p','var_r']
print("pose rows replay/vendor", len(pc), len(pv), "max abs diff", np.abs(pc[cols].values-pv[cols].values).max(axis=0).round(6))
rc = pd.read_csv(out+'/rel_cb.csv'); rv = pd.read_csv(raw+'/relative_angles.csv')
print("rel rows replay/vendor", len(rc), len(rv), "angle max diff", np.abs(rc.x_angle.values-rv.x_angle_rad.values).max(), np.abs(rc.width.values-rv.width.values).max())
t = pc.t_ns.values/1e9
print("pose cb first/last t", t[0], t[-1], "span", t[-1]-t[0], "rate over span", (len(t)-1)/(t[-1]-t[0]))
dt = np.diff(t)*1e3; print("pose cb dt ms pct 50/90/99/99.9", np.percentile(dt,[50,90,99,99.9]).round(3), "max", dt.max().round(1), "at row", np.argmax(dt)+1)
big = np.where(dt>20)[0]; print("gaps >20 ms:", [(int(i+1), round(float(dt[i]),1)) for i in big][:20])
fc = pd.read_csv(out+'/fov_cb.csv'); ft = fc.groupby('n').t_ns.first().values/1e9
print("fov cb n", len(ft), "span", ft[-1]-ft[0], "rate", (len(ft)-1)/(ft[-1]-ft[0]), "first fov t", ft[0])
m = pd.read_csv(out+'/msgs.csv', header=None, names=['t','sev','layer','code','msg'])
for _,r in m.iterrows():
    if 'Unknown coded' not in r.msg: print(round(r.t/1e9,3), r.sev, r.layer, r.code, r.msg)
u = m[m.msg.str.contains('Unknown')]; print("unknown-beacon msgs", len(u), "t range", u.t.min()/1e9, u.t.max()/1e9)
# frozen/inflated pose stretch
sd = np.sqrt(pc[['var_x','var_y','var_z']].values).max(1)
bad = sd>0.10
runs=[]; i=0
while i<len(bad):
    if bad[i]:
        j=i
        while j<len(bad) and bad[j]: j+=1
        runs.append((i+1,j,j-i, round(t[i],2), round(t[j-1]-t[i],3), round(sd[i:j].max(),2))); i=j
    else: i+=1
print("episodes with max pos sigma>10cm (row_start,row_end,n,t_start,dur_s,max_sigma_m):", runs)
frz = np.r_[False, np.all(np.diff(pc[['x','y','z']].values,axis=0)==0,axis=1)]
print("rows with exactly frozen position:", frz.sum())
i=0; fr=[]
while i<len(frz):
    if frz[i]:
        j=i
        while j<len(frz) and frz[j]: j+=1
        fr.append((i+1,j-i, round(t[i],2), round(t[j-1]-t[i],3))); i=j
    else: i+=1
print("frozen runs (row,n,t,dur):", [f for f in fr if f[1]>3])
# rate while tracking well (exclude frozen rows)
ok = ~frz
print("pose rate excluding frozen rows over span:", ok.sum()/(t[-1]-t[0]))
