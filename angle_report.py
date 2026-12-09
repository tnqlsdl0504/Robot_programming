#!/usr/bin/env python3
'''Offline diagnostic: recorded raw radian angles, 0..360 degree representation,
and nearest-turn reconstruction. Never publishes commands. Unwrapping is
ambiguous if a joint moves >=180 degrees between samples or resets its encoder.'''
import csv, math, struct, sys, zipfile
from pathlib import Path

def rows(data):
    channels={}; messages=[]
    def scan(b):
        i=0
        while i+9<=len(b):
            op,n=struct.unpack_from('<BQ',b,i); i+=9
            d=b[i:i+n]; i+=n
            if len(d)!=n: raise ValueError('Truncated MCAP record')
            if op==4:
                cid,sid,l=struct.unpack_from('<HHI',d);channels[cid]=d[8:8+l].decode()
            elif op==5:
                cid,seq,t,pt=struct.unpack_from('<HIQQ',d);messages.append((t,cid,d[22:]))
            elif op==6:
                if struct.unpack_from('<I',d,28)[0]!=0: raise ValueError('Compressed chunks unsupported; use uncompressed recorder')
                ln=struct.unpack_from('<Q',d,32)[0];scan(d[40:40+ln])
    if data[:8]!=b'\x89MCAP0\r\n': raise ValueError('Not MCAP')
    scan(data[8:-8]); t0=min(t for t,_,_ in messages); prev=[None,None]; cont=[None,None]; last=None
    for t,cid,d in sorted(messages):
        if channels[cid]!='/robot_state': continue
        e='<' if d[1]==1 else '>'; q=struct.unpack_from(e+'8f',d,4)[4:6]
        if not all(math.isfinite(x) for x in q): continue
        jumps=[]
        for i,x in enumerate(q):
            jump=0 if prev[i] is None else x-prev[i]; jumps.append(abs(jump)>math.pi)
            cont[i]=x if prev[i] is None else cont[i]+math.atan2(math.sin(jump),math.cos(jump));prev[i]=x
        yield [(t-t0)/1e9,*q,*(math.degrees(x)%360 for x in q),*(math.degrees(x) for x in cont),*jumps,0 if last is None else (t-last)/1e9]
        last=t

def main():
    if len(sys.argv)!=2: raise SystemExit('Usage: python3 angle_report.py diagnostics.zip')
    src=Path(sys.argv[1]); out=src.with_name(src.stem+'_angles.csv')
    with zipfile.ZipFile(src) as z:
        names=[n for n in z.namelist() if n.endswith('.mcap')]
        if len(names)!=1: raise ValueError('Expected one MCAP file')
        values=list(rows(z.read(names[0])))
    if not values: raise ValueError('No robot_state messages')
    with out.open('w',newline='') as f:
        w=csv.writer(f); w.writerow(['time_sec','q1_raw_rad','q2_raw_rad','q1_0_360_deg','q2_0_360_deg','q1_unwrapped_est_deg','q2_unwrapped_est_deg','q1_raw_jump_gt_pi','q2_raw_jump_gt_pi','feedback_gap_sec']);w.writerows(values)
    print(out, len(values),'samples; raw >pi jumps:',sum(a[7] for a in values),sum(a[8] for a in values));print('Unwrapped estimates do not certify physical travel or firmware command semantics.')
if __name__=='__main__': main()
