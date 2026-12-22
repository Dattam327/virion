import numpy as np, re, sys, os
def readlist(path, n_expected=None, vec=False, boundary=None):
    t=open(path).read()
    if boundary:
        i=t.index('boundaryField'); j=t.index(boundary,i); t=t[j:]
        m=re.search(r'value\s+nonuniform\s+List<\w+>\s*(\d+)\s*\(',t)
    else:
        m=re.search(r'internalField\s+nonuniform\s+List<\w+>\s*(\d+)\s*\(',t)
        if m is None:
            m2=re.search(r'internalField\s+uniform\s+([^;]+);',t); return None
    n=int(m.group(1)); s=t[m.end():]
    if vec:
        a=np.array(re.findall(r'\(([^()]+)\)',s[:s.index('\n)')+2])[:n],dtype=object)
        return np.array([list(map(float,x.split())) for x in a])
    return np.array(s[:s.index('\n)')].split()[:n],float)
def mesh(case):
    pm=case+'/constant/polyMesh/'
    def body(f):
        t=open(pm+f).read(); i=t.index('}'); t=t[i+1:]; m=re.search(r'(\d+)\s*\(',t); return t[m.end():t.rindex(')')]
    pts=np.array([list(map(float,x.split())) for x in re.findall(r'\(([^()]+)\)',body('points'))])
    faces=np.array([list(map(int,x.split())) for x in re.findall(r'4\(([^()]+)\)',body('faces'))])
    own=np.array(body('owner').split(),int)
    b=open(pm+'boundary').read(); m=re.search(r'hull\s*\{[^}]*nFaces\s+(\d+);\s*startFace\s+(\d+);',b)
    nf,sf=int(m.group(1)),int(m.group(2))
    return pts,faces,own,sf,nf
def cellcentres(pts,faces,own,ncell):
    # approximate cell centre = mean of face centres of all faces owned/neighboured; use owner-only mean of points
    return None
def drag(case, t, rho=1000.0, nu=1e-6, wedge=5.0):
    pts,faces,own,sf,nf=mesh(case)
    d=f'{case}/{t}'
    p=readlist(d+'/p'); U=readlist(d+'/U',vec=True); nutw=readlist(d+'/nut',boundary='hull')
    hf=faces[sf:sf+nf]; ho=own[sf:sf+nf]
    fp=pts[hf]; fc=fp.mean(1); Sf=0.5*np.cross(fp[:,2]-fp[:,0],fp[:,3]-fp[:,1])
    A=np.linalg.norm(Sf,axis=1); n=Sf/A[:,None]
    # cell centre of owner: mean of its 8 points = face points + opposite face; approximate with centroid of all faces of the cell
    # build from structured knowledge: use all faces owned by cell (internal) - cheap alternative: read C via writeCellCentres not available; compute
    own_all=own; nb=None
    cc=np.zeros((U.shape[0],3)); cnt=np.zeros(U.shape[0])
    allfc=pts[faces].mean(1)
    np.add.at(cc,own_all,allfc); np.add.at(cnt,own_all,1)
    nbr_txt=open(case+'/constant/polyMesh/neighbour').read(); i=nbr_txt.index('}'); s=nbr_txt[i+1:]; m=re.search(r'(\d+)\s*\(',s)
    nei=np.array(s[m.end():s.rindex(')')].split(),int)
    np.add.at(cc,nei,allfc[:len(nei)]); np.add.at(cnt,nei,1)
    cc/=cnt[:,None]
    y=np.einsum('ij,ij->i',fc-cc[ho],n)
    Uc=U[ho]; Ut=Uc-np.einsum('ij,ij->i',Uc,n)[:,None]*n
    tau=rho*(nu+nutw)[:,None]*Ut/y[:,None]
    Fp=(rho*p[ho])[:,None]*Sf; Fv=tau*A[:,None]
    k=360.0/wedge
    Fpx=Fp[:,0].sum()*k; Fvx=Fv[:,0].sum()*k
    utau=np.sqrt(np.linalg.norm(tau,axis=1)/rho); yp=y*utau/nu
    return -Fpx, -Fvx, yp, fc, p[ho], np.linalg.norm(tau,axis=1)
if __name__=='__main__':
    case=sys.argv[1]
    ts=sorted([x for x in os.listdir(case) if re.fullmatch(r'\d+',x) and x!='0'],key=int)
    for t in ts:
        dp,dv,yp,*_=drag(case,t); print(case,t,'pressure %.3f N  viscous %.3f N  total %.3f N  y+ mean %.0f (5-95%%: %.0f-%.0f)'%(dp,dv,dp+dv,yp.mean(),*np.percentile(yp,[5,95])))
