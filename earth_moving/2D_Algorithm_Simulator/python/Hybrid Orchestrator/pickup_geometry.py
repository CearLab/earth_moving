"""Closed-cell contact: any polyline/square intersection collects the whole pile.

The path is the shovel-center polyline, in grid coordinates. Edge and corner
contact count. No extra width buffer is applied to this requested cell-contact
abstraction; it is not a calibrated swept shovel/particle simulation.
"""
import numpy as np
from shapely import box,intersects
from shapely.geometry import LineString,Point


def contacted_cells(route_cells,candidates):
    """Return (x,y) candidates touched by a route through cell centers, once each."""
    route=list(route_cells)
    candidates=list(dict.fromkeys(tuple(p) for p in candidates))
    if not route or not candidates:return ()
    points=[(x+.5,y+.5) for x,y in route]
    shape=LineString(points) if len(points)>1 else Point(*points[0])
    coordinates=np.asarray(candidates,dtype=float)
    squares=box(coordinates[:,0],coordinates[:,1],coordinates[:,0]+1,coordinates[:,1]+1)
    return tuple(p for p,touched in zip(candidates,intersects(shape,squares)) if touched)


def point_cell_distance(point,cell):
    x,y=cell
    return float(np.hypot(max(x-point[0],0,point[0]-x-1),max(y-point[1],0,point[1]-y-1)))


def cell_cell_distance(a,b):
    return float(np.hypot(max(abs(a[0]-b[0])-1,0),max(abs(a[1]-b[1])-1,0)))
