#!/usr/bin/env python3
# Arrival histogram of input 0 (web /api/transit): how long before presentation
# packets reach the decode, against what the DAC8 needs. Usage: tools/transit.py [ip]
import json,urllib.request,sys
d=json.load(urllib.request.urlopen('http://%s/api/transit' % (sys.argv[1] if len(sys.argv) > 1 else '169.254.127.2'),timeout=3))
h=d['hist']; tot=[sum(x) for x in h]; N=sum(tot)
print('packets',N,'even/odd',tot,'part_late',d['part_late_frames'],'late',d['late'])
need_us=(d['dma_ahead_frames']+d['fifo_frames'])*1e6/d['rate']
print(f"DAC8 needs >= {need_us:.0f} us before PT (DMA ahead {d['dma_ahead_frames']} + FIFO {d['fifo_frames']} frames)")
def edge(b): return -1 if b==0 else (b-1)*25
for b in range(len(h[0])):
    e,o=h[0][b],h[1][b]
    if e or o: print(f"{edge(b):5d}..{edge(b)+25:5d} us  even {e:7d}  odd {o:7d}  {'#'*min(60,int(60*(e+o)/max(1,max(a+c for a,c in zip(*h)))))}")
import itertools
cum=0; all_=[a+c for a,c in zip(*h)]
for q in (1e-6,1e-5,1e-4,1e-3,0.01,0.5):
    c=0
    for b,v in enumerate(all_):
        c+=v
        if c>=q*N: print(f"quantile {q:g}: <= {edge(b)+25} us"); break
