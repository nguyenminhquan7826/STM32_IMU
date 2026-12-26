import serial,time,sys,re,statistics as st
now=lambda:time.clock_gettime(time.CLOCK_MONOTONIC_RAW)
duration=int(sys.argv[1])
assert duration in (120,300)
p=[]
with serial.Serial('/dev/ttyACM0',115200,timeout=.25,exclusive=True) as s,open(sys.argv[2],'x') as f:
 time.sleep(2)
 s.reset_input_buffer()
 start=now()
 while now()-start<duration:
  b=s.read_until(size=256)
  h=now()-start
  print(h,b.hex(),file=f)
  m=re.fullmatch(rb'HSEBENCH,1,(\d+),(\d+),ready=1,css=1,pll_hse=1,bench_only=1\r\n',b)
  if not m:
   if not p and h<.3: continue
   sys.exit('Invalid frame or timeout at '+str(h))
  i,t=map(int,m.groups())
  if p and (i!=p[-1][1]+1 or not 0<t-p[-1][2]<80 or not 0<h-p[-1][0]<.08):sys.exit('Discontinuity at '+str(h))
  p.append((h,i,t))
if len(p)<250 or p[-1][0]-p[0][0]<duration-1:sys.exit('Insufficient data')
x=st.mean(a for a,i,b in p)
y=st.mean(b for a,i,b in p)
d=100*(sum((a-x)*(b-y) for a,i,b in p)/sum((a-x)**2 for a,i,b in p)/1000-1)
print('N',len(p),'drift_pct',round(d,6),'max_gap_ms',round(1000*max(q[0]-r[0] for r,q in zip(p,p[1:])),3))
sys.exit(0 if abs(d)<.1 else 2)
