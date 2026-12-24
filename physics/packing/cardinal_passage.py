"""Signed four-neighbour actions and their bounded continuous corner connections."""
import math

import numpy as np

from planner import DIR


def corners(cells):
    if len(cells)<2: return list(cells)
    turns=[cells[0]]
    previous=None
    for a,b in zip(cells,cells[1:]):
        direction=(b[0]-a[0],b[1]-a[1])
        if direction==(0,0): continue
        if direction not in DIR: raise ValueError("4방향 격자 연결 오류")
        if previous is not None and direction!=previous: turns.append(a)
        previous=direction
    if previous is not None: turns.append(cells[-1])
    return turns


def merge(sections):
    route=[]
    for cells in sections:
        if route and cells and tuple(route[-1])!=tuple(cells[0]):
            raise ValueError("연속되지 않은 예약 통로")
        route.extend(cells[1:] if route else cells)
    return route


def passage(grid,occupied,a,b,gear,source,goal):
    """Select the grid action before constructing its execution curve."""
    source,goal=tuple(source),tuple(goal)
    delta=np.subtract(goal,source)
    if not any(delta): return [source]
    directions=[(axis,int(np.sign(d))) for axis,d in enumerate(delta) if d]
    def heading(q):
        return (round((q[2]-grid.origin[2])/(math.pi/2))+(2 if gear<0 else 0))%4
    def heading_cost(h,target):
        return min((h-target)%4,(target-h)%4)
    choices=[]
    for order in [directions,*([directions[::-1]] if len(directions)==2 else [])]:
        cells=[source]
        headings=[]
        for axis,sign in order:
            step=(sign,0) if axis==0 else (0,sign)
            headings.append(DIR.index(step))
            for j in range(abs(delta[axis])):
                x,y=cells[-1]
                cells.append((x+step[0],y+step[1]))
        if any(not (0<=x<grid.width and 0<=y<grid.height) or occupied[y,x] for x,y in cells):
            continue
        cost=heading_cost(heading(a),headings[0])+heading_cost(heading(b),headings[-1])
        choices.append((cost,cells))
    return min(choices,key=lambda item:item[0])[1] if choices else None


def follows_passage(grid,cells,poses,max_offset):
    # Check distance to the actual straight runs in map metres, including
    # off-centre starts. Reservations still enclose every physical hull sample.
    verts=grid.centers(corners(cells))
    points=poses[:,:2]
    if len(verts)==1: return np.linalg.norm(points-verts[0],axis=1).max()<=max_offset
    v=np.diff(verts,axis=0)
    diff=points[:,None,:]-verts[:-1]
    t=np.clip((diff*v).sum(axis=2)/(v*v).sum(axis=1),0.,1.)
    distance=np.linalg.norm(diff-t[:,:,None]*v,axis=2)
    return bool(distance.min(axis=1).max()<=max_offset)


def direction(cells,first):
    if len(cells)<2: return None
    a,b=cells[:2] if first else cells[-2:]
    return DIR.index((b[0]-a[0],b[1]-a[1]))
