import sys, struct, numpy as np, collections
data = open(sys.argv[1],'rb').read()
off=0; last_ts=None
fc=[]; fts=[]; masks=collections.Counter(); devt=[]
imu=[]
while off < len(data):
    tag = data[off+3:off+6]; ln = struct.unpack_from('<H', data, off+6)[0]
    if tag == b'0F\x88': last_ts = struct.unpack_from('<Q', data, off+8)[0]
    elif tag in (b'790', b'781'):
        c, m, sid, dt = struct.unpack_from('<IHHI', data, off+8)
        masks[(tag, m & 0x7fff, sid)] += 1
        if tag == b'781': fc.append(c); fts.append(last_ts); devt.append(dt)
    off += ln
fc=np.array(fc, dtype=np.int64); fts=np.array(fts, dtype=np.int64); devt=np.array(devt,dtype=np.int64)
print("mask/sid counts", dict(masks))
print("IMU recs", len(fc), "frame counter", fc[0], fc[-1], "span", fc[-1]-fc[0]+1)
d = np.diff(fc); print("counter diffs", collections.Counter(d.tolist()).most_common(8))
dur = (fts[-1]-fts[0])/1e7
print("host span of frames (s)", dur, "rate frames/host-s", (len(fc)-1)/dur, "counter rate", (fc[-1]-fc[0])/dur)
dd = np.diff(devt); print("dev time diffs", collections.Counter(dd.tolist()).most_common(6))
print("dev time span", devt[-1]-devt[0], "per frame", (devt[-1]-devt[0])/(fc[-1]-fc[0]))
# host ts gaps
hd = np.diff(fts)/1e4
print("host inter-frame ms pct", np.percentile(hd,[1,50,99,99.9]), "max", hd.max())
