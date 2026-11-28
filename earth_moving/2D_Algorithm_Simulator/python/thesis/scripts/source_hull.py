"""Source eligibility on the hull of pile CENTERS and the full target polygon."""
from shapely.geometry import GeometryCollection,MultiPoint,Point
from scene_geometry import target_polygon


def source_hull(config,material):
    target_config=config['target']
    target=target_polygon(config)
    piles=[(x,y) for x,y,n in material if n>0 and not target.contains(Point(x+.5,y+.5))]
    points=MultiPoint([(x+.5,y+.5) for x,y in piles])
    hull=GeometryCollection([target,points]).convex_hull
    tolerance=1e-9*max(1,config['grid_size'])
    # Include points on straight hull edges, not only hull vertices. Target
    # geometry is the same buffered polygon used by the authoritative planner.
    eligible=tuple(sorted((x,y) for x,y in piles
                          if hull.boundary.distance(Point(x+.5,y+.5))<=tolerance))
    return hull,eligible
