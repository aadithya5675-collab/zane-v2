"""2-D closed loop for the camera + lidar rover: which settings keep it out of trouble? (analysis: docs/ANALYSIS_runs_2026-12-22_camera.md)
Runs the rover's own decide() / turn_angle() / EscapeController / LocalGrid; stand-in for nav2's collision monitor. The lidar sees only tall things; the camera has
its true view, 0.6 s delay, two-frame confirmation, memory, misses that last ~3 s, things hidden behind others and position slips while turning; turns overshoot
+3.7 +- 1.5 deg. 'old' = a camera really 22.9 deg down but taken for 14. A touch counts with the measured outline (wall tests 2026-12-19).
Scenes: tables (thin tall legs, low rails), rocks (12-19, 3 of 4 too low for the lidar), lane (60-80 cm wide).
  python bench/camera_sim.py [scenes] [first seed] [processes] ["setting;setting"] ["tables;rocks;lane"]      (50 scenes, 6 settings: about 1 min on 13 processes)
Research script: dense, no ROS. Not modelled: sand, slopes, craters, wheel stall, supply dips."""
import os
for v in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS'): os.environ[v]='1'
import sys,math,json,time,numpy as np,yaml; from multiprocessing import Pool; from pathlib import Path
R=str(Path(__file__).resolve().parents[1])+'/'; sys.path.insert(0,R+'packages/zane_drive')
from zane_drive.avoid import decide,turn_angle,find_gap,_strip
from zane_drive.escape import EscapeController,LocalGrid
CFG=yaml.safe_load(open(R+'packages/zane_drive/config/forward_avoid.yaml'))['forward_avoid']['ros__parameters']
DT=1/13.4; BX,FX,HW=-.54,.31,.24; W=3.5; H=.24; T0=math.radians(22.9); T1=math.radians(14.)
def scene(kind,rng):
    """(N,4): x, y, radius, kind (1 tall, 0 low rock, -1 low rail). 7 x 7 m room, start at (-2.6, 0) facing +x"""
    o=[]
    if kind=='lane':
        g=rng.uniform(.60,.80); L=rng.uniform(1.5,2.5); x0=-1.5+rng.uniform(0,.3); y0=rng.uniform(-.08,.08); a=math.radians(rng.uniform(-6,6)); c,s=math.cos(a),math.sin(a)
        for y in(-g/2-.02,g/2+.02):
            for x in np.arange(0,L,.06): o.append((x0+c*x-s*y,y0+s*x+c*y,.031,1))
        for y in np.arange(g/2+.08,3.4,.12): o+=[(x0,y0+y,.062,1),(x0,y0-y,.062,1)]                    # the lane is the only way
        if rng.random()<.5: o.append((x0+L+.9,y0+rng.uniform(-.25,.25),.10,0))
        return np.array(o)
    if kind=='tables':
        for _ in range(rng.integers(3,6)):
            for _ in range(50):
                cx,cy,th=rng.uniform(-1.6,2.8),rng.uniform(-2.8,2.8),rng.uniform(0,math.pi); L,B=rng.uniform(1.0,1.5),rng.uniform(.6,.8)
                if math.hypot(cx+2.6,cy)<1.9: continue
                c,s=math.cos(th),math.sin(th); P=[(cx+c*a-s*b,cy+s*a+c*b) for a,b in((-L/2,-B/2),(L/2,-B/2),(L/2,B/2),(-L/2,B/2))]
                for i in range(4):
                    (x0,y0),(x1,y1)=P[i],P[(i+1)%4]; o.append((x0,y0,.025,1)); n=int(math.hypot(x1-x0,y1-y0)/.04)
                    o+=[(x0+(x1-x0)*k/n,y0+(y1-y0)*k/n,.02,-1) for k in range(1,n)]
                break
        m=rng.integers(3,7)
    else: m=rng.integers(12,20)
    for _ in range(m):
        for _ in range(50):
            x,y,r=rng.uniform(-2.0,3.0),rng.uniform(-3.0,3.0),rng.uniform(.05,.15)
            if math.hypot(x+2.6,y)>1.15+r: o.append((x,y,r,int(rng.random()<.25))); break
    return np.array(o)
def rel(xy,p): c,s=math.cos(p[2]),math.sin(p[2]); dx,dy=xy[:,0]-p[0],xy[:,1]-p[1]; return c*dx+s*dy,-s*dx+c*dy
RB,RF,RH=-.532,.303,.234
def touch(o,p):
    c,s=math.cos(p[2]),math.sin(p[2])
    for a,b in((RB,-RH),(RB,RH),(RF,-RH),(RF,RH)):
        if abs(p[0]+c*a-s*b)>W or abs(p[1]+s*a+c*b)>W: return True
    x,y=rel(o,p); return bool((np.hypot(x-np.clip(x,RB,RF),y-np.clip(y,-RH,RH))<o[:,2]).any())
A=np.radians(np.arange(0,360,1.))
def lidar(T,p,rng,drop):
    lx,ly=p[0]-.053*math.sin(p[2]),p[1]+.053*math.cos(p[2]); ux,uy=np.cos(A+p[2]),np.sin(A+p[2])
    with np.errstate(divide='ignore'): r=np.minimum(np.where(ux>0,(W-lx)/ux,(-W-lx)/ux),np.where(uy>0,(W-ly)/uy,(-W-ly)/uy))
    ox,oy=T[:,0]-lx,T[:,1]-ly; dd=np.hypot(ox,oy); k=dd<3.2
    sm=k&(T[:,2]<=.05)
    if sm.sum()>60:                                                         # many small cells: only the few rays that can meet them
        d,rr=dd[sm][:,None],T[sm,2][:,None]; b=np.degrees(np.arctan2(oy[sm],ox[sm])-p[2])%360; j=np.arange(-7,8)[None]; bi=np.round(b)[:,None].astype(int)+j; off=np.radians(bi-b[:,None]); q=d*np.sin(off); h=np.abs(q)<rr
        np.minimum.at(r,(bi[h]%360),(d*np.cos(off)-np.sqrt(np.maximum(rr**2-q**2,0)))[h]); k&=~sm
    if k.any():
        ox,oy,r2=ox[k][None],oy[k][None],T[k,2][None]**2; t=ox*ux[:,None]+oy*uy[:,None]; d2=ox**2+oy**2-t**2
        r=np.minimum(r,np.where((t>0)&(d2<r2),t-np.sqrt(np.maximum(r2-d2,0)),np.inf).min(1))
    r=r+rng.normal(0,.01,360); k=(r<3)&(rng.random(360)>drop); return np.column_stack((r[k]*np.cos(A[k]),.053+r[k]*np.sin(A[k])))
def faces(o,p):
    big=o[:,2]>.03; b=o[big]; cx,cy=p[0]+.23*math.cos(p[2]),p[1]+.23*math.sin(p[2]); th=np.arctan2(cy-b[:,1],cx-b[:,0]); out=[np.column_stack((o[~big,:2],np.zeros((~big).sum()),o[~big,3]))]
    for a in(-1.2,-.6,0.,.6,1.2): out.append(np.column_stack((b[:,0]+b[:,2]*np.cos(th+a),b[:,1]+b[:,2]*np.sin(th+a),np.zeros(len(b)),b[:,3])))
    return np.vstack(out)
def camera(o,p,rng,opt,turning,t=0.,U=None):
    o=o[np.hypot(o[:,0]-p[0],o[:,1]-p[1])<2.6]; o=faces(o,p)
    x,y=rel(o,p); d=x-.23-o[:,2]; ok=d>.2345; x,y,d,kind=x[ok],y[ok],d[ok],o[ok,3]
    if not len(d): return np.zeros((0,2))
    z=d*math.cos(T0)+H*math.sin(T0); see=np.abs(y)<math.tan(math.radians(38))*z
    e=math.radians(opt.get('err',8.9 if opt.get('old') else 0.))
    if e:
        a=np.arctan2(H,d)-e; rep=np.where(a>.02,H/np.tan(np.maximum(a,.02)),9.); y=y*(rep*math.cos(T0-e)+H*math.sin(T0-e))/z
    else: rep=d
    see&=(rep>=opt.get('near',.30))&(rep<=opt.get('range',1.6))
    seg=np.floor(o[ok,0]/.25).astype(int)*7+np.floor(o[ok,1]/.25).astype(int)*3; pr=rng.random(64)[seg%64] if U is None else np.maximum(U[(seg*31+int(t/3)*17+int(p[2]/.5)*13)%4096],rng.random(64)[seg%64]-.08); see&=pr<np.where(kind<0,.6,.92)*(.5 if turning else 1.)     # rails are found in ~60 % of frames
    if U is not None and len(d):                                            # hidden behind something nearer
        b=np.floor(np.degrees(np.arctan2(y,d))/2.).astype(int); front={}
        for i in np.nonzero(kind>=0)[0]: front[b[i]]=min(front.get(b[i],9.),d[i])
        see&=np.array([d[i]<front.get(b[i],9.)+.15 for i in range(len(d))])
    n=int(see.sum()); return np.column_stack((.23+rep[see]+rng.normal(0,.02)+rng.normal(0,.01,n),y[see]+rng.normal(0,.007 if U is not None else .015)))
KK=np.arange(0,17)*.05
def monitor(P,v,w):
    if not len(P): return 1.
    P=P[np.hypot(P[:,0],P[:,1])<1.0]
    if len(P)<3: return 1.
    th=w*KK; X=v*KK if abs(w)<1e-6 else v/w*np.sin(th); Y=0*KK if abs(w)<1e-6 else v/w*(1-np.cos(th)); c,s=np.cos(th)[:,None],np.sin(th)[:,None]; dx,dy=P[None,:,0]-X[:,None],P[None,:,1]-Y[:,None]; x,y=c*dx+s*dy,-s*dx+c*dy
    n=((x>BX)&(x<FX)&(np.abs(y)<HW)).sum(1)>=3
    return 1. if not n.any() else max(0,int(np.argmax(n))-1)*.05/.8
def first(o,q,hit):
    """object touched: a new one? and what / where"""
    x,y=rel(o,q); g=np.hypot(x-np.clip(x,RB,RF),y-np.clip(y,-RH,RH))-o[:,2]; i=int(np.argmin(g))
    if g[i]>=0: k=('wall',)
    elif o[i,3]<0: k=('low rail',i//10)
    else: k=('tall' if o[i,3]>0 else 'low rock',i)
    new=k not in hit; hit.add(k); part='-' if g[i]>=0 else 'front' if x[i]>FX-.02 else 'rear end' if x[i]<BX+.02 else 'side'
    return new,k[0],part
EV=[]; HARD=1
def run(a):
    kind,seed,opt=a; o=scene(kind,np.random.default_rng(seed)); T=o[o[:,3]>0]; esc_on=opt.get('X',0); cfg=dict(CFG,side_margin=opt.get('E',0.),**opt.get('cfg',{}))
    if esc_on: cfg['reverse_enabled']=False
    p=[-2.6,0.,0.]; est=[0.,0.]; rng=np.random.default_rng(seed+10_000); V=opt.get('V',.20); lat=opt.get('lat',.6); ttl=opt.get('ttl',6.); drop=opt.get('drop',.15)
    hard=opt.get('hard',HARD); U=np.random.default_rng(seed+77).random(4096) if hard else None; crate=1.
    t=0.; mem={}; prev=set(); que=[]; nextf=0.; turn=None; turning=0; tend=-9.; busy=-1.; move=None; bump=[]; hit=set(); cells=set(); touches=0; anch=(p[0],p[1],0.); norev=-1.; touching=False; dist=still=far=stuck=wait=0.; turns=seen=0; tail=[]; esc=EscapeController() if esc_on else None; grid=LocalGrid() if esc_on else None; held0=None; nesc=0; EV.clear()
    def touch_(q,how):
        nonlocal touches,touching
        if not touching:
            n,what,part=first(o,q,hit)
            if n: touches+=1; EV.append((how,what,part))
        touching=True
    def campts():
        Q=[(i*.05,j*.05) for (i,j),m in mem.items() if m[1]]+[(b[0],b[1]) for b in bump if t<b[2]]
        if not Q: return np.zeros((0,2))
        x,y=rel(np.array(Q),p); wide=np.abs(y)<HW; x=np.where(wide&(x>.11)&(x<.33),.33,x); k=~((x>BX)&(x<FX)&wide); return np.column_stack((x[k],y[k]))
    def start(act):
        nonlocal turn,move
        if act[0]=='turn': turn=act[1]+math.copysign(math.radians(rng.normal(3.7,1.5)),act[1])
        else: v=.25 if act[0]=='drive' else -.25; dur=act[1]/.25; move=[v,(act[2]/dur if act[0]=='reverse' else 0.),act[1],t+3*dur+.5]
    while t<60.:
        if t>=nextf: que.append((t+lat,t,tuple(p) if not hard else (p[0]+rng.normal(0,.01),p[1]+rng.normal(0,.01),p[2]+rng.normal(0,.05 if turn is not None else .006)),camera(o,p,rng,opt,turn is not None,t,U))); nextf=t+.4
        while que and que[0][0]<=t:
            _,tc,q,pts=que.pop(0); c,s=math.cos(q[2]),math.sin(q[2]); cur=set()
            for x,y in pts:
                k=(int(round((q[0]+c*x-s*y)/.05)),int(round((q[1]+s*x+c*y)/.05))); cur.add(k)
                mem[k]=(tc,x<.75 or mem.get(k,(0,0,0))[1] or any((k[0]+i,k[1]+j) in prev for i in range(-2,3) for j in range(-2,3)),0)
            prev=cur
            if mem:                                                        # forget_flat
                K=np.array(list(mem)); x,y=rel(K*.05,q); x=x-.23
                for k in K[(x>=.40)&(x<=opt.get('range',1.6)-.2)&(np.abs(y)<.72*x)]:
                    k=(int(k[0]),int(k[1]))
                    if k in cur or any((k[0]+i,k[1]+j) in cur for i in range(-2,3) for j in range(-2,3)): continue
                    m=mem[k]
                    if m[2]>=1: del mem[k]
                    else: mem[k]=(m[0],m[1],m[2]+1)
            if tc>=tend+.1: seen+=1
        mem={k:v for k,v in mem.items() if t-v[0]<ttl or math.hypot(k[0]*.05-p[0],k[1]*.05-p[1])<.9}; t+=DT; v=w=0.; L=None; q=None
        gp=lambda: (p[0],p[1],p[2]) if esc_on=='odom' else (est[0],est[1],p[2])
        if turn is not None:
            st=math.copysign(min(1.0*DT,abs(turn)),turn); q=[p[0],p[1],p[2]+st]; turn-=st
            if touch(o,q): touch_(q,'turn'); turn=None; busy=t+4.
            else: p=q; touching=False
            if turn is None or abs(turn)<1e-6:
                turn=None; tend=t; seen=0
                if hard:
                    q=[p[0]+rng.normal(0,.02),p[1]+rng.normal(0,.02),p[2]]
                    if not touch(o,q): p=q
                    crate=rng.uniform(.5,1.2)
        elif t<busy: pass
        else:
            L=lidar(T,p,rng,drop); cam=campts() if not opt.get('nocam') else np.zeros((0,2))
            if opt.get('LF') and len(cam) and len(L): cam=cam[np.hypot(cam[:,None,0]-L[None,:,0],cam[:,None,1]-L[None,:,1]).min(1)>.10]
            if esc_on: grid.update(t,gp(),L,(0.,.053)); len(cam) and grid.mark(gp(),cam)
            if move is not None and move[0]>0 and len(cam) and _strip(cam,cfg,FX+.25).any(): move=None
            if move is not None: v,w=move[0],move[1]
            else:
                act=None
                if esc_on and esc.active:
                    act=esc.next_action(t,grid,gp())
                    if act[0]=='exit': turning=0; act=None
                    elif act[0]!='wait': start(act)
                if act is None:
                    cx,cy=cam[:,0],cam[:,1]; m=opt.get('Ec')
                    if m: f=cx>FX; cx,cy=np.concatenate((cx,cx[f],cx[f])),np.concatenate((cy,cy[f]+m,cy[f]-m))
                    al=np.vstack((L,np.column_stack((cx,cy)))); v0,w0,nt=decide(al,cfg if t>norev else dict(cfg,reverse_enabled=False),turning)
                    if v0<0: move=[-.25,w0,.11,t+1.]; turning=0; norev=t+1.9
                    elif v0==0 and w0==0:
                        if esc_on and t>=esc.cooldown_until: esc.enter(t,p[2],gp()[:2]); nesc+=1
                    elif v0==0:
                        ent=False
                        if esc_on:
                            g=find_gap(al,cfg)
                            if esc.check_turn(t,gp()[:2],nt,g[nt][0] is not None,sum(r for _,r in g.values())): esc.enter(t,p[2],gp()[:2]); nesc+=1; ent=True
                        if not ent:
                            g=turn_angle(al,cfg,nt); cap=opt.get('C')
                            if cap: g=math.copysign(min(abs(g),math.radians(cap)),g)
                            if esc_on: esc.turned(t,g)
                            turning=nt; turns+=1; start(('turn',g))
                    elif opt.get('B') and tend>0 and seen<opt['B'] and t-tend<2.: wait+=DT
                    else:
                        turning=0; v=V*(.85 if w0 else 1.); w=w0*.8*crate if w0 else rng.normal(0,.03 if hard else .01)
                        if esc_on: esc.drove_on(gp()[:2])
        if v:
            f=monitor(np.vstack((L,np.repeat(cam,3,0))) if opt.get('cm') and len(cam) else L,v,w); normal=move is None; est[0]+=v*f*DT*math.cos(p[2]); est[1]+=v*f*DT*math.sin(p[2])      # what the pulses say, also while pushing
            q=[p[0]+v*f*DT*(1+rng.uniform(-.1,.1))*math.cos(p[2]),p[1]+v*f*DT*math.sin(p[2]),p[2]+w*f*DT]; ok=not touch(o,q)
            if ok: dist+=abs(v)*f*DT*(v>0); p=q; touching=False
            else: touch_(q,'drive' if v>0 else 'reverse')
            if move is not None:
                move[2]-=abs(v)*f*DT if ok else 0.
                if move[2]<=0 or t>move[3] or not ok: move=None; busy=t+(.5 if not ok else 0.)
            if normal and (not ok or f<.25):
                stuck+=DT
                if stuck>1.5 and hard and rng.random()<.35: stuck=-2.          # lidar share below 30 %: stuck not noticed for a while
                if stuck>1.5:                                                 # the lidar stuck check
                    if opt.get('D'):
                        c,s=math.cos(p[2]),math.sin(p[2])
                        if not ok: bump+=[(p[0]+c*.36-s*yy,p[1]+s*.36+c*yy,t+10.) for yy in np.arange(-.22,.23,.05)]
                        if not esc_on: bump+=[(p[0]+c*.36-s*yy,p[1]+s*.36+c*yy,t+10.) for yy in np.arange(-.22,.23,.05)]; move=[-.2,0.,.25,t+3.]
                    if esc_on and t>=esc.cooldown_until: esc.enter(t,p[2],gp()[:2]); nesc+=1
                    stuck=0.
            elif normal: stuck=0.
        cells.add((int(p[0]//.5),int(p[1]//.5))); tail.append((p[0],p[1]))
        if len(tail)>67: tail.pop(0)
        if math.hypot(anch[0]-p[0],anch[1]-p[1])>.10: anch=(p[0],p[1],t)
        still=max(still,t-anch[2])
        far=max(far,math.hypot(p[0]+2.6,p[1]))
    return [touches,dist,still,far,turns,wait,nesc,len(cells),sum(e[2]=='rear end' or e[0]=='reverse' for e in EV)]
ARC={'cfg':{'arc_check':True}}; BEST=dict(ARC,X=1)          # the curve check is on in the rover whatever the yaml says (forward_avoid never reads arc_check)
VAR={'as it ran 2026-12-22':dict(ARC,old=1),'tilt':ARC,'tilt + escape':BEST,'tilt + escape, no curve check':{'X':1},'tilt + escape, 0.28 m/s':dict(BEST,V=.28),'tilt + escape, 0.35 m/s':dict(BEST,V=.35)}
MORE={'camera off':dict(ARC,nocam=1),'tilt + escape + look after turns':dict(BEST,B=1),'tilt + escape + turns max 30':dict(BEST,C=30),'tilt + escape + side 5 cm':dict(BEST,E=.05),'tilt + escape + lidar first':dict(BEST,LF=1),
 'tilt + escape + range 2.2':dict(BEST,range=2.2),'tilt + escape + 20 s memory':dict(BEST,ttl=20.),'tilt + escape + half the delay':dict(BEST,lat=.35),'tilt + escape, 2 deg off':dict(BEST,err=2.),'tilt + escape, 4 deg off':dict(BEST,err=4.)}
def show(v,q): bad=(q[:,0]>0)|(q[:,2]>10); return f'  {v:44s} needs you {100*bad.mean():3.0f} % | touches in {100*np.mean(q[:,0]>0):3.0f} % of runs ({q[:,0].mean():.2f}/run) | one spot for >10 s {100*np.mean(q[:,2]>10):3.0f} % | driven {q[:,1].mean():4.1f} m, furthest {q[:,3].mean():.1f} | turns {q[:,4].mean():4.1f}, looked {q[:,5].mean():.1f} s, escapes {q[:,6].mean():.1f} | through the lane (> 4.2 m) {100*np.mean(q[:,3]>4.2):.0f} % | touched with the back {100*np.mean(q[:,8]>0):.0f} %'
if __name__=='__main__':
    a=sys.argv[1:]+['']*5; n,s0,np_=int(a[0] or 50),int(a[1] or 1000),int(a[2] or 12); names=a[3].split(';') if a[3] else list(VAR); ALL={**VAR,**MORE}
    with Pool(np_) as P:
        for kind in (a[4] or 'tables;rocks').split(';'):
            print(f'--- {kind}: {n} scenes, 60 s each',flush=True); Q=P.map(run,[(kind,s0+i,ALL[v]) for v in names for i in range(n)],chunksize=2)
            for i,v in enumerate(names): print(show(v,np.array(Q[i*n:(i+1)*n],float)),flush=True)
