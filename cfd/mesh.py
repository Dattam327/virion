import numpy as np, sys, os
from scipy.ndimage import gaussian_filter1d
import geom
EPS=geom.EPS
def resample(poly, hfun):
    seg=np.linalg.norm(np.diff(poly,axis=0),axis=1); s=np.r_[0,np.cumsum(seg)]
    S=s[-1]; ss=np.linspace(0,S,20001); h=hfun(ss)
    u=np.r_[0,np.cumsum(np.diff(ss)/((h[1:]+h[:-1])/2))]; n=max(2,int(round(u[-1])))
    st=np.interp(np.linspace(0,u[-1],n+1),u,ss)
    return np.c_[np.interp(st,s,poly[:,0]),np.interp(st,s,poly[:,1])], st
KS=3.0; NIT=3; HMIN=0.003; GR=0.15; HAX=0.003
PROFILE='base'
def build(scale=1.0, L=0.9745, out='case/constant/polyMesh', wall_first=0.0012):
    body=geom.body_profile() if PROFILE=='base' else geom.faired_profile(nose=(PROFILE=='clean'))[0]
    # corner arc-lengths for clustering
    seg=np.linalg.norm(np.diff(body,axis=0),axis=1); s=np.r_[0,np.cumsum(seg)]
    ang=np.zeros(len(body))
    t=np.diff(body,axis=0); a=np.arctan2(t[:,1],t[:,0]); da=np.abs((np.diff(a)+np.pi)%(2*np.pi)-np.pi)
    ang[1:-1]=da; corners=s[ang>0.05]; corners=np.r_[0,corners,s[-1]]
    hmin, hmax = HMIN/scale, 0.008/scale
    def hb(ss):
        d=np.min(np.abs(ss[:,None]-corners[None,:]),axis=1); return np.minimum(hmax,hmin+GR*d)
    B_body,_=resample(body,hb)
    X_in=0.7245+3*L; X_out=-0.25-7*L
    def axis_pts(x0,x1,h0,ratio):
        xs=[x0]; h=h0; dirn=np.sign(x1-x0)
        while abs(xs[-1]-x1)>h: xs.append(xs[-1]+dirn*h); h=min(h*ratio,0.15/scale)
        xs[-1]=x1; return np.array(xs)
    wake=axis_pts(-0.25,X_out,HAX/scale,1.0+0.06/scale)[::-1]
    up=axis_pts(0.7245,X_in,HAX/scale,1.0+0.08/scale)
    B=np.vstack([np.c_[wake,np.full(len(wake),EPS)][:-1], B_body, np.c_[up,np.full(len(up),EPS)][1:]])
    nw=len(wake)-1; nb=len(B_body)
    wall=np.zeros(len(B)-1,bool); wall[nw:nw+nb-1]=True   # boundary edges on body
    # arc length along B
    sB=np.r_[0,np.cumsum(np.linalg.norm(np.diff(B,axis=0),axis=1))]
    Rout=3*L
    d=[0.0]; h=wall_first/scale; r=1.0+0.12/scale
    while d[-1]<Rout: d.append(d[-1]+h); h=min(h*r,0.25/scale)
    d=np.array(d); d=d*(Rout-EPS)/d[-1]; Nj=len(d)
    P=np.zeros((len(B),Nj,2)); P[:,0]=B; cur=B.copy()
    dist=np.maximum(np.maximum(-0.25-B[:,0],B[:,0]-0.7245),0)
    WX=np.clip((dist-0.15)/0.4,0,1)
    for j in range(1,Nj):
        hj=d[j]-d[j-1]
        tg=np.zeros_like(cur); tg[1:-1]=cur[2:]-cur[:-2]; tg[0]=[1,0]; tg[-1]=[1,0]
        tg/=np.linalg.norm(tg,axis=1)[:,None]
        n=np.c_[-tg[:,1],tg[:,0]]
        sc_=np.r_[0,np.cumsum(np.linalg.norm(np.diff(cur,axis=0),axis=1))]
        sg=max(0.001,KS*d[j])
        w=np.exp(-0.5*((sc_[:,None]-sc_[None,:])/sg)**2)
        n=(w@n)/w.sum(1)[:,None]; n/=np.linalg.norm(n,axis=1)[:,None]
        new=cur+hj*n
        new[0,0]=B[0,0]; new[-1,0]=B[-1,0]
        for it in range(NIT):
            new[1:-1]+=0.1*(new[2:]+new[:-2]-2*new[1:-1])
        new[:,0]=WX*B[:,0]+(1-WX)*new[:,0]
        cur=new; P[:,j]=cur
    return P, wall, nw, nb
def cell_areas(P):
    a=P[:-1,:-1]; b=P[1:,:-1]; c=P[1:,1:]; dd=P[:-1,1:]
    cr=lambda u,v: u[...,0]*v[...,1]-u[...,1]*v[...,0]
    return 0.5*(cr(c-a,dd-b))
def write_polymesh(P, wall, outdir, wedge_deg=5.0):
    Ni,Nj=P.shape[0]-1,P.shape[1]-1
    a=np.radians(wedge_deg/2)
    X=P[...,0]; R=P[...,1]
    pts=np.zeros((Ni+1,Nj+1,2,3))
    for k,sgn in enumerate((-1,1)):
        pts[...,k,0]=X; pts[...,k,1]=R*np.cos(a); pts[...,k,2]=sgn*R*np.sin(a)
    pid=lambda i,j,k:(i*(Nj+1)+j)*2+k
    cid=lambda i,j: j*Ni+i
    flat=pts.reshape(-1,3)
    faces=[];own=[];nei=[];ftype=[]
    for j in range(Nj):
        for i in range(Ni):
            if i<Ni-1:
                faces.append([pid(i+1,j,0),pid(i+1,j+1,0),pid(i+1,j+1,1),pid(i+1,j,1)]); own.append(cid(i,j)); nei.append(cid(i+1,j)); ftype.append(0)
            if j<Nj-1:
                faces.append([pid(i,j+1,0),pid(i,j+1,1),pid(i+1,j+1,1),pid(i+1,j+1,0)]); own.append(cid(i,j)); nei.append(cid(i,j+1)); ftype.append(1)
    patches=[]
    def add(name,ptype,fl):
        patches.append((name,ptype,len(faces),len(fl)))
        for f,o in fl: faces.append(f); own.append(o); ftype.append(len(patches)+1)
    bot_w=[];bot_a=[]
    for i in range(Ni):
        f=([pid(i,0,0),pid(i,0,1),pid(i+1,0,1),pid(i+1,0,0)],cid(i,0)); (bot_w if wall[i] else bot_a).append(f)
    add('hull','wall',bot_w); add('axis','patch',bot_a)
    add('top','patch',[([pid(i,Nj,0),pid(i,Nj,1),pid(i+1,Nj,1),pid(i+1,Nj,0)],cid(i,Nj-1)) for i in range(Ni)])
    add('outlet','patch',[([pid(0,j,0),pid(0,j+1,0),pid(0,j+1,1),pid(0,j,1)],cid(0,j)) for j in range(Nj)])
    add('inlet','patch',[([pid(Ni,j,0),pid(Ni,j+1,0),pid(Ni,j+1,1),pid(Ni,j,1)],cid(Ni-1,j)) for j in range(Nj)])
    add('back','wedge',[([pid(i,j,0),pid(i+1,j,0),pid(i+1,j+1,0),pid(i,j+1,0)],cid(i,j)) for j in range(Nj) for i in range(Ni)])
    add('front','wedge',[([pid(i,j,1),pid(i+1,j,1),pid(i+1,j+1,1),pid(i,j+1,1)],cid(i,j)) for j in range(Nj) for i in range(Ni)])
    faces=np.array(faces); own=np.array(own)
    # orient faces: normal from owner centroid outward
    ncell=Ni*Nj
    cc=np.zeros((ncell,3))
    for j in range(Nj):
        for i in range(Ni):
            cc[cid(i,j)]=pts[i:i+2,j:j+2].reshape(-1,3).mean(0)
    fp=flat[faces]; fc=fp.mean(1); nrm=np.cross(fp[:,2]-fp[:,0],fp[:,3]-fp[:,1])
    flip=np.einsum('ij,ij->i',nrm,fc-cc[own])<0
    ftype=np.array(ftype)
    for ty in np.unique(ftype):
        m=ftype==ty; fl=flip[m].mean()>0.5
        print('type',ty,'flip frac',round(flip[m].mean(),4))
        if fl: faces[m]=faces[m][:,::-1]
    os.makedirs(outdir,exist_ok=True)
    hdr=lambda cls,obj: 'FoamFile\n{\n    version 2.0;\n    format ascii;\n    class %s;\n    location "constant/polyMesh";\n    object %s;\n}\n'%(cls,obj)
    with open(outdir+'/points','w') as f:
        f.write(hdr('vectorField','points')+'%d\n(\n'%len(flat)); f.write('\n'.join('(%.16g %.16g %.16g)'%tuple(p) for p in flat)); f.write('\n)\n')
    with open(outdir+'/faces','w') as f:
        f.write(hdr('faceList','faces')+'%d\n(\n'%len(faces)); f.write('\n'.join('4(%d %d %d %d)'%tuple(q) for q in faces)); f.write('\n)\n')
    note='"nPoints:%d  nCells:%d  nFaces:%d  nInternalFaces:%d"'%(len(flat),ncell,len(faces),len(nei))
    for name,arr,cls in (('owner',own,'labelList'),('neighbour',np.array(nei),'labelList')):
        with open(outdir+'/'+name,'w') as f:
            f.write(hdr(cls,name).replace('}\n','    note %s;\n}\n'%note,1)+'%d\n(\n'%len(arr)); f.write('\n'.join(map(str,arr))); f.write('\n)\n')
    with open(outdir+'/boundary','w') as f:
        f.write(hdr('polyBoundaryMesh','boundary')+'%d\n(\n'%len(patches))
        for name,pt,st,nf in patches:
            f.write('    %s\n    {\n        type %s;\n%s        nFaces %d;\n        startFace %d;\n    }\n'%(name,pt,'        inGroups 1(wall);\n' if pt=='wall' else '',nf,st))
        f.write(')\n')
    return ncell
if __name__=='__main__':
    scale=float(sys.argv[1]); out=sys.argv[2]
    P,wall,nw,nb=build(scale)
    A=cell_areas(P); print('grid',P.shape,'cells',A.size,'minA',A.min(),'neg',(A<=0).sum())
    np.save(out+'_P.npy',P)
    if (A<=0).sum()==0: print('ncell',write_polymesh(P,wall,out+'/constant/polyMesh'))
def nonconvex(P):
    a=P[:-1,:-1]; b=P[1:,:-1]; c=P[1:,1:]; d=P[:-1,1:]
    cr=lambda u,v: u[...,0]*v[...,1]-u[...,1]*v[...,0]
    q=np.stack([cr(b-a,d-a),cr(c-b,a-b),cr(d-c,b-c),cr(a-d,c-d)])
    return np.argwhere((q<=0).any(0))
