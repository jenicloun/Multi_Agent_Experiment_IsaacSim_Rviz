"""복도 시뮬레이션에서 차체와 적재물이 차지하는 공간을 계산한다."""
import numpy as np

TRAVEL_PADDING=.032
TURN_PADDING=.055
DOCK_HEADING_TOLERANCE=.042
# Conservative simulation design deceleration, m/s². Measured wheel feedback guards docking.
SERVICE_DECEL=(.22,.30)


def extent(model,cargo):
    lo,hi=np.array(model["bounds"],dtype=float)[:,:2]
    if cargo:
        lo=np.minimum(lo,cargo[:2])
        hi=np.maximum(hi,cargo[2:4])
    return lo,hi


def rectangle(lo,hi,pad=0.):
    x,y=lo-pad
    X,Y=hi+pad
    return [(x,y),(X,y),(X,Y),(x,Y)]
