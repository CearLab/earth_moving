"""Shared target geometry, deployment and fixed-extent grid remapping."""
import copy
import math
import random
import sys
from collections import Counter
from simulator_paths import ROOT,FROZEN
if not FROZEN and str(ROOT/'Hybrid Orchestrator') not in sys.path:
    sys.path.insert(0,str(ROOT/'Hybrid Orchestrator'))
from shapely.geometry import Point
from shapely.affinity import scale,translate
from target_zones import resolve_target_zone
from scenario_configs import SCENARIOS

SHAPES=('circle','rectangle','ellipse','semicircle','l_shape','concave','amorphous')
LABELS=dict(circle='Circle',rectangle='Rectangle',ellipse='Ellipse',semicircle='Semicircle',
            l_shape='Thin L',concave='Concave L',amorphous='Amorphous')
PRESETS=dict(rectangle='rectangle_target',ellipse='ellipse_target',semicircle='semicircle_target',
             l_shape='l_shape_target',concave='concave_target',amorphous='amorphous_target')


def target_polygon(config):
    target=config['target']
    if target.get('shape','circle')=='circle':
        # Preserve the historic circle discretization for existing scenes.
        polygon=Point(*target['center']).buffer(target['radius'])
    else:polygon=resolve_target_zone(target).geometry
    if polygon.is_empty or not polygon.is_valid or polygon.area<=0:raise ValueError('Invalid target geometry')
    return polygon


def cell_size(config):
    size=float(config.get('world_size',config['grid_size']))/config['grid_size']
    if not math.isfinite(size) or size<=0:raise ValueError('Map extent must be positive and finite')
    return size


def polygon_target(polygon,label='polygon',radius=None):
    center=polygon.centroid
    return dict(shape='polygon',preset=label,center=[center.x,center.y],
                vertices=[list(p) for p in polygon.exterior.coords[:-1]],
                radius=radius or max(polygon.bounds[2]-polygon.bounds[0],polygon.bounds[3]-polygon.bounds[1])/2)


def fit_target(config,polygon,label=None):
    n=config['grid_size'];x0,y0,x1,y1=polygon.bounds
    if x1-x0>n or y1-y0>n:raise ValueError('Target does not fit inside the map')
    polygon=translate(polygon,xoff=max(-x0,min(0,n-x1)),yoff=max(-y0,min(0,n-y1)))
    if not any(polygon.contains(Point(x+.5,y+.5)) for x in range(n) for y in range(n)):
        raise ValueError('Target must contain at least one cell center; enlarge it or use smaller cells')
    return polygon


def set_shape(config,shape):
    c=copy.deepcopy(config);old=target_polygon(c);center=old.centroid
    if shape=='circle':
        radius=math.sqrt(old.area/Point(0,0).buffer(1).area)
        p=fit_target(c,Point(center.x,center.y).buffer(radius))
        c['target']=dict(shape='circle',center=[p.centroid.x,p.centroid.y],radius=radius)
    else:
        base=SCENARIOS[PRESETS[shape]].target_zone.geometry
        factor=math.sqrt(old.area/base.area)
        p=scale(base,xfact=factor,yfact=factor,origin='centroid')
        p=translate(p,xoff=center.x-p.centroid.x,yoff=center.y-p.centroid.y)
        c['target']=polygon_target(fit_target(c,p),shape)
    return c


def move_target(config,center):
    c=copy.deepcopy(config)
    if c['target'].get('shape','circle')=='circle':
        radius=c['target']['radius'];n=c['grid_size']
        center=[max(radius,min(n-radius,float(v))) for v in center]
        fit_target(c,Point(*center).buffer(radius));c['target']['center']=center
        return c
    p=target_polygon(c);old=p.centroid
    p=fit_target(c,translate(p,xoff=center[0]-old.x,yoff=center[1]-old.y))
    if c['target'].get('shape','circle')=='circle':c['target']['center']=[p.centroid.x,p.centroid.y]
    else:c['target']=polygon_target(p,c['target'].get('preset',c['target'].get('shape','polygon')))
    return c


def resize_target(config,factor):
    c=copy.deepcopy(config)
    if c['target'].get('shape','circle')=='circle':
        c['target']['radius']*=factor
        return move_target(c,c['target']['center'])
    p=fit_target(c,scale(target_polygon(c),xfact=factor,yfact=factor,origin='centroid'))
    c['target']=polygon_target(p,c['target'].get('preset',c['target'].get('shape','polygon')))
    return c


def deploy(config,count,seed):
    if not isinstance(count,int) or not 0<=count<=100000:raise ValueError('Pebble count must be an integer from 0 to 100000')
    if not isinstance(seed,int):raise ValueError('Deployment seed must be an integer')
    c=copy.deepcopy(config);p=target_polygon(c);n=c['grid_size']
    cells=[(x,y) for x in range(n) for y in range(n) if not p.contains(Point(x+.5,y+.5))]
    if count and not cells:raise ValueError('No source cells remain outside the target')
    rng=random.Random(seed);counts=Counter(rng.choice(cells) for _ in range(count))
    c['material']=[[x,y,k] for (x,y),k in sorted(counts.items())]
    c['deployment']=dict(pebbles=count,seed=seed)
    return c


def regrid(config,n):
    if not isinstance(n,int) or not 5<=n<=100:raise ValueError('Cells per side must be from 5 to 100')
    c=copy.deepcopy(config);old=c['grid_size'];factor=n/old
    c['world_size']=float(c.get('world_size',old));c['grid_size']=n
    counts=Counter()
    p=scale(target_polygon(config),xfact=factor,yfact=factor,origin=(0,0))
    if config['target'].get('shape','circle')=='circle':
        c['target']['center']=[v*factor for v in config['target']['center']]
        c['target']['radius']*=factor
    else:c['target']=polygon_target(p,config['target'].get('preset',config['target'].get('shape','polygon')))
    fit_target(c,p)
    old_target=target_polygon(config);eligible={}
    for x,y,k in config['material']:
        desired=((x+.5)*factor,(y+.5)*factor)
        new=(min(n-1,int(desired[0])),min(n-1,int(desired[1])))
        inside=old_target.contains(Point(x+.5,y+.5))
        if p.contains(Point(new[0]+.5,new[1]+.5))!=inside:
            if inside not in eligible:
                eligible[inside]=[(a,b) for a in range(n) for b in range(n) if p.contains(Point(a+.5,b+.5))==inside]
            if not eligible[inside]:raise ValueError('Resolution cannot preserve source/target membership')
            new=min(eligible[inside],key=lambda q:((q[0]+.5-desired[0])**2+(q[1]+.5-desired[1])**2,q))
        counts[new]+=k
    c['material']=[[x,y,k] for (x,y),k in sorted(counts.items()) if k]
    return c
