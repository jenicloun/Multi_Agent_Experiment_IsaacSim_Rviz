"""Conservative separation of individual fixed-arm colliders along booked curves."""
import numpy as np

from footprint import PEER_PADDING_M


# A separating projection is sufficient. If these axes cannot prove a gap,
# leave the pair occupied in CBS. Include diagonals through chassis corners.
AXES=np.array([(1.,0.,0.),(0.,1.,0.),(0.,0.,1.),(1.,1.,0.),(1.,-1.,0.),
               (1.,0.,1.),(1.,0.,-1.),(0.,1.,1.),(0.,1.,-1.)]).T
XY_SUPPORT=abs(AXES[:2]).sum(axis=0)


def intervals(parts,poses,tracking,interpolation):
    p=np.asarray(poses)
    c,s=np.cos(p[:,2]),np.sin(p[:,2])
    rotations=np.stack((c,s,-s,c),axis=1).reshape(-1,2,2)
    axes=rotations@AXES[:2]
    origins=p[:,:2]@AXES[:2]
    pad=(PEER_PADDING_M+tracking+interpolation)*XY_SUPPORT+PEER_PADDING_M*abs(AXES[2])
    left=[];right=[]
    for vertices in parts:
        projected=(vertices[:,:2]@axes+origins[:,None,:]
                   +vertices[:,2,None]*AXES[2])
        left.append(projected.min(axis=(0,1))-pad)
        right.append(projected.max(axis=(0,1))+pad)
    return np.array(left),np.array(right)


def clash(left,right):
    lo,hi=left
    low,high=right
    return bool(np.any(np.all((hi[:,None]>=low)&(lo[:,None]<=high),axis=2)))


def measured_clash(m,poses):
    if not m.envelopes.pose_clash(poses): return False
    parts=getattr(m,"navigation_parts",None)
    if not parts or len(parts)!=2: return True
    return clash(*(intervals(parts[i],[p],0.,0.) for i,p in enumerate(poses)))
