import numpy as np
EPS=0.0005  # axis offset (m)
def fillet_poly(P, radii):
    """P: list of (x,r) corners; radii per vertex (0 = sharp). returns dense polyline"""
    P=np.array(P,float); out=[P[0]]
    for k in range(1,len(P)-1):
        a,b,c=P[k-1],P[k],P[k+1]; R=radii[k]
        if R<=0: out.append(b); continue
        u=(a-b)/np.linalg.norm(a-b); v=(c-b)/np.linalg.norm(c-b)
        th=np.arccos(np.clip(u@v,-1,1)); d=R/np.tan(th/2)
        d=min(d,0.45*np.linalg.norm(a-b),0.45*np.linalg.norm(c-b)); R=d*np.tan(th/2)
        p1=b+u*d; p2=b+v*d; bis=(u+v)/np.linalg.norm(u+v); cen=b+bis*R/np.sin(th/2)
        a1=np.arctan2(*(p1-cen)[::-1]); a2=np.arctan2(*(p2-cen)[::-1])
        da=(a2-a1+np.pi)%(2*np.pi)-np.pi
        for t in np.linspace(0,1,16): out.append(cen+R*np.array([np.cos(a1+da*t),np.sin(a1+da*t)]))
    out.append(P[-1]); return np.array(out)
def body_profile(rc=0.004, rv=0.004):
    m=1e-3; Rt=79.375*m
    # from base corner (aft) to dome shoulder, increasing x; then hemisphere to tip
    pts=[(-250,EPS/m),(-250,40),(-40,101),(-4,101),(-4,97),(0,97),(0,79.375),(30,79.375),(30,95),(70,95),(70,79.375),
         (260,79.375),(260,95),(300,95),(300,79.375),(620,79.375),(620,97),(642,97),(642,82.5)]
    P=[(x*m,r*m) for x,r in pts]
    radii=[0]+[rv]*(len(P)-2)+[0]
    # concave corners get rc
    P_=np.array(P)
    for k in range(1,len(P)-1):
        a,b,c=P_[k-1],P_[k],P_[k+1]; cr=(b-a)[0]*(c-b)[1]-(b-a)[1]*(c-b)[0]
        radii[k]= rc if cr>0 else rv   # left turn (walking +x with fluid above) = concave
    radii[1]=rv
    poly=fillet_poly(P,radii)
    th=np.linspace(np.pi/2,0,60)[1:]; xc=0.642; R=0.0825
    dome=np.c_[xc+R*np.cos(th), R*np.sin(th)]; dome[-1,1]=EPS
    return np.vstack([poly,dome])
def faired_profile(rc=0.004, rv=0.004, ang=20.0, nose=False):
    m=1e-3; tn=np.tan(np.radians(ang)); Rt=79.375
    xs=np.arange(0,620.001,0.5)
    r=np.full_like(xs,Rt)
    feats=[(-40,0,97 if False else 97),(30,70,95),(260,300,95),(620,642,97)]
    for a,b,H in feats:
        r=np.maximum(r,H-tn*np.maximum(np.maximum(a-xs,xs-b),0))
    # aft lip: from (0,97) ramp fore
    # simplify: keep points where slope changes
    keep=[0]
    s=np.diff(r)
    for k in range(1,len(xs)-1):
        if abs(s[k]-s[k-1])>1e-9: keep.append(k)
    keep.append(len(xs)-1)
    env=[(xs[k],r[k]) for k in keep]
    th0=np.arccos(82.5/97.0); tp=(642+82.5*np.sin(th0),82.5*np.cos(th0))
    pts=[(-250,EPS/m),(-250,40),(-40,101),(-4,101),(-4,97)]+env+([(620,97),(642,97),tp] if nose else [(620,97),(642,97),(642,82.5)])
    # remove duplicates
    out=[pts[0]]
    for p in pts[1:]:
        if np.hypot(p[0]-out[-1][0],p[1]-out[-1][1])>1.0: out.append(p)
    P=[(x*m,y*m) for x,y in out]; P_=np.array(P)
    radii=[0]*len(P)
    for k in range(1,len(P)-1):
        a,b,c=P_[k-1],P_[k],P_[k+1]; cr=(b-a)[0]*(c-b)[1]-(b-a)[1]*(c-b)[0]
        radii[k]= rc if cr>0 else rv
    poly=fillet_poly(P,radii)
    th=np.linspace(np.pi/2-(th0 if nose else 0),0,60)[1:]; xc=0.642; R=0.0825
    dome=np.c_[xc+R*np.cos(th), R*np.sin(th)]; dome[-1,1]=EPS
    return np.vstack([poly,dome]), out
