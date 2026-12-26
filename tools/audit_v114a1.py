import sys,json,binascii,statistics as st
from pathlib import Path

def fit(p):
 x=[r[1] for r in p];y=[r[2] for r in p];m=st.mean(x);n=st.mean(y)
 return 100*(sum((a-m)*(b-n) for a,b in zip(x,y))/sum((a-m)**2 for a in x)/1000-1)
def run(path):
 groups=[[]];errors=[];pending=b'';bad=False
 for line in Path(path).open():
  r=json.loads(line);h=r['host_s'];pending+=bytes.fromhex(r['hex'])
  while b'\n' in pending:
   row,pending=pending.split(b'\n',1)
   if not row.startswith(b'TEL,2,'):continue
   body,_,crc=row.rstrip().rpartition(b',');f=body.split(b',')
   if crc.upper()!=b'%04X'%binascii.crc_hqx(body,65535) or len(f)!=28:errors.append(h);continue
   if int(f[10]) or int(f[7]) or float(f[8]):raise ValueError('Not stationary')
   s,t=int(f[2]),int(f[3]);g=groups[-1];u=t
   if g:
    a,b,c,d=g[-1];dt=(t-d)%2**32
    if (s-a)%2**32!=1 or not 0<h-b<.08 or not 0<dt<=80 or abs(dt-1000*(h-b))>25:
     print('boundary',a,s,'host_ms',round(1000*(h-b),3),'MCU_ms',dt);groups.append([]);g=groups[-1]
    else:u=c+dt
   g.append((s,h,u,t))
 start=next((i for i,g in enumerate(groups) if len(g)>=25),None)
 if start is None:print('NO LOCK');return True
 h0=groups[start][0][1];late=sum(h>=h0 for h in errors)
 print(path,'startup_valid',sum(map(len,groups[:start])),'startup_rejected',len(errors)-late,'postlock_rejected',late)
 bad=bool(late or len(groups)>start+1 or pending);fits=0
 for g in groups[start:]:
  if len(g)<250 or g[-1][1]-g[0][1]<10:bad=True;continue
  fits+=1;print('seq',g[0][0],g[-1][0],'N',len(g),'drift_pct',round(fit(g),6))
  windows={}
  for r in g:windows.setdefault(int((r[1]-g[0][1])/30),[]).append(r)
  for k,w in windows.items():
   if w[-1][1]-w[0][1]>=10:print('window_start_s',30*k,'N',len(w),'drift_pct',round(fit(w),5))
 return bad or not fits
if __name__=='__main__':
 if sys.argv[1:2]==["--bench"]:
  from audit_tel2_clock import capture_chunks, diagnostic, replay_chunks
  device,seconds,target=sys.argv[2:]
  if not 10<=int(seconds)<=3600:sys.exit("10..3600 s")
  path=Path(target)
  diagnostic(capture_chunks(device,int(seconds),path))
  sys.exit(2 if run(path) else 0)
 if len(sys.argv)<2:sys.exit('usage: python3 audit_v114a1.py capture.jsonl ...')
 sys.exit(2 if any([run(p) for p in sys.argv[1:]]) else 0)
