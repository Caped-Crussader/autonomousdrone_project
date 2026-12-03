import sys, struct, collections, datetime
path = sys.argv[1]
data = open(path,'rb').read()
N = len(data)
print("file size", N)
TRAIL = b'\xfe\xfd\xfc\xfb\x00\x00\x00\x00'
off = 0
recs = []
bad = 0
while off < N:
    if data[off:off+3] != b'sDs':
        # resync
        nxt = data.find(b'sDs', off+1)
        bad += 1
        if nxt < 0: break
        print("resync at", off, "->", nxt)
        off = nxt; continue
    tag = data[off+3:off+6]
    ln = struct.unpack_from('<H', data, off+6)[0]
    if data[off+ln-8:off+ln] != TRAIL:
        print("bad trailer at", off, tag, ln); bad += 1
    recs.append((off, tag, ln))
    off += ln
print("records", len(recs), "bad", bad, "end off", off)
cnt = collections.Counter((r[1][:2], ) for r in recs)
cnt2 = collections.Counter(r[1] for r in recs)
for k,v in sorted(cnt2.items(), key=lambda kv:-kv[1]):
    lens = collections.Counter(r[2] for r in recs if r[1]==k)
    first = next(r[0] for r in recs if r[1]==k)
    print(repr(k), v, "first@", first, "lens", dict(lens.most_common(5)))
# timestamps
ts = [struct.unpack_from('<Q', data, o+8)[0] for (o,t,l) in recs if t==b'0F\x88']
def ft(x): return datetime.datetime(1601,1,1)+datetime.timedelta(microseconds=x/10)
print("timestamp recs", len(ts), "first", ft(ts[0]), "last", ft(ts[-1]), "dur s", (ts[-1]-ts[0])/1e7)
import statistics
d = [(b-a)/1e4 for a,b in zip(ts,ts[1:])]
print("ts diff ms median", statistics.median(d), "min", min(d), "max", max(d), "neg", sum(1 for x in d if x<0))
# config records
for (o,t,l) in recs:
    if t[:1] in (b'5',b'6') or t in (b'756', b'76\x00') or t[:2]==b'7S' or t[:2]==b'7C' or t[:2]==b'7D' or t[:2]==b'7X':
        pass
print("--- 756 records (map) ---")
for (o,t,l) in recs:
    if t==b'756':
        p = data[o+8:o+l-8]
        a = struct.unpack('<IIiiii', p)
        print(o, p.hex(' '), "->", a, "id", a[1], "coords/65536", [round(v/65536,5) for v in a[2:]])
print("--- other non-stream records ---")
for (o,t,l) in recs:
    if t not in (b'0F\x88', b'790', b'781', b'5@5', b'756'):
        p = data[o+8:o+l-8]
        s = p[:96]
        print(o, repr(t), l, s.hex(' '), repr(bytes(c if 32<=c<127 else 46 for c in s)))
