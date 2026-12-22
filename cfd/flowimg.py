import numpy as np, sys, forces, mesh, geom
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
case,t,V,out,title=sys.argv[1],sys.argv[2],float(sys.argv[3]),sys.argv[4],sys.argv[5]
prof=sys.argv[6] if len(sys.argv)>6 else 'base'; scale=float(sys.argv[7]) if len(sys.argv)>7 else 1.0
mesh.PROFILE=prof
P,*_=mesh.build(scale)
Ni,Nj=P.shape[0]-1,P.shape[1]-1
U=forces.readlist(f'{case}/{t}/U',vec=True)   # cell order cid=j*Ni+i
Um=np.linalg.norm(U,axis=1).reshape(Nj,Ni).T/V
quads=np.stack([P[:-1,:-1],P[1:,:-1],P[1:,1:],P[:-1,1:]],2)  # Ni,Nj,4,2
fig,ax=plt.subplots(figsize=(16,5.2),dpi=150)
fig.patch.set_facecolor('#14181f'); ax.set_facecolor('#14181f')
for sgn in (1,-1):
    q=quads.copy(); q[...,1]*=sgn
    pc=PolyCollection(q.reshape(-1,4,2),array=Um.reshape(-1),cmap='turbo',edgecolors='none',antialiased=False)
    pc.set_clim(0,1.3); ax.add_collection(pc)
body=geom.body_profile() if prof=='base' else geom.faired_profile(nose=(prof=='clean'))[0]
bx=np.r_[body[:,0],body[::-1,0]]; by=np.r_[body[:,1],-body[::-1,1]]
ax.fill(bx,by,color='#2b2f36',ec='w',lw=0.6,zorder=5)
ax.set_xlim(-1.0,1.0); ax.set_ylim(-0.32,0.32); ax.set_aspect('equal'); ax.invert_xaxis()
ax.set_xlabel('x (m), flow from left to right in this view', color='w'); ax.set_ylabel('r (m)', color='w'); ax.tick_params(colors='w')
for s in ax.spines.values(): s.set_color('#555')
cb=fig.colorbar(pc,ax=ax,fraction=0.025,pad=0.01); cb.set_label('|U| / U∞',color='w'); cb.ax.yaxis.set_tick_params(color='w'); plt.setp(cb.ax.get_yticklabels(),color='w')
ax.set_title(title,color='w',fontsize=13,loc='left')
plt.tight_layout(); plt.savefig(out,facecolor=fig.get_facecolor())
