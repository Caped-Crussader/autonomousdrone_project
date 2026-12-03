import sys, numpy as np, pandas as pd
d = sys.argv[1]
p = pd.read_csv(f"{d}/pose_6dof.csv"); r = pd.read_csv(f"{d}/relative_angles.csv"); f = pd.read_csv(f"{d}/fov_report.csv")
print(p.shape, r.shape, f.shape)
print("pose idx", p.idx.min(), p.idx.max(), "unique", p.idx.nunique(), "diff counts", p.idx.diff().value_counts().head())
print("valid counts", p.valid.value_counts().to_dict())
print("rel frame_idx", r.frame_idx.min(), r.frame_idx.max(), "unique", r.frame_idx.nunique())
print("rel frame diff", r.frame_idx.drop_duplicates().diff().value_counts().head(8).to_dict())
print("fov idx", f.idx.min(), f.idx.max(), "unique", f.idx.nunique())
print(r.groupby('beacon_id').agg(n=('frame_idx','size'), I_med=('intensity','median'), I_min=('intensity','min'), I_max=('intensity','max'), W_med=('width','median'), W_max=('width','max'), W_min=('width','min'), first=('frame_idx','min'), last=('frame_idx','max')))
print(f.groupby('beacon_id').agg(n=('idx','size'), sc_mean=('sensor_count','mean'), first=('idx','min'), last=('idx','max')))
print(f.sensor_count.value_counts())
# per frame count of beacons
print("beacons per rel frame", r.groupby('frame_idx').size().value_counts().sort_index().to_dict())
print("dup (frame,beacon)", r.duplicated(['frame_idx','beacon_id']).sum())
# invalid pose stretches
v = p.valid.values
runs=[]; i=0
while i < len(v):
    j=i
    while j < len(v) and v[j]==v[i]: j+=1
    runs.append((v[i], p.idx.iloc[i], p.idx.iloc[j-1], j-i)); i=j
print("valid runs", runs[:20], len(runs))
print(p[p.valid==0].head())
