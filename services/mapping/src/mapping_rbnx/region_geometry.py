"""Simple polygon validation and inclusive geometry, in map meters."""
import math


def cross(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def on_segment(p, a, b):
    return abs(cross(a,b,p)) <= 1e-10 and all(min(a[i],b[i])-1e-10 <= p[i] <= max(a[i],b[i])+1e-10 for i in (0,1))


def segments_intersect(a, b, c, d):
    x,y,z,w=cross(a,b,c),cross(a,b,d),cross(c,d,a),cross(c,d,b)
    return ((x>0 and y<0 or x<0 and y>0) and (z>0 and w<0 or z<0 and w>0)) or any((on_segment(c,a,b),on_segment(d,a,b),on_segment(a,c,d),on_segment(b,c,d)))


def polygon_of(value):
    if not isinstance(value,(list,tuple)) or not 3 <= len(value) <= 128:
        raise ValueError('polygon must contain 3 to 128 vertices')
    points=[]
    for p in value:
        if not isinstance(p,(list,tuple)) or len(p)!=2 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) for v in p):
            raise ValueError('polygon vertices must be finite [x, y] coordinates')
        points.append([float(v) for v in p])
    if points[-1]==points[0]:points.pop()
    if len(points)<3 or len({tuple(p) for p in points})!=len(points):
        raise ValueError('polygon must have at least 3 distinct vertices without duplicates')
    edges=list(zip(points,points[1:]+points[:1]))
    for i,(a,b) in enumerate(edges):
        prev=points[i-1]
        if abs(cross(prev,a,b))<1e-10 and sum((prev[k]-a[k])*(b[k]-a[k]) for k in (0,1))>0:
            raise ValueError('polygon edges must not overlap')
        for j,(c,d) in enumerate(edges):
            if j<=i+1 or (i==0 and j==len(edges)-1):continue
            if segments_intersect(a,b,c,d):raise ValueError('polygon must not self-intersect')
    if abs(sum(a[0]*b[1]-b[0]*a[1] for a,b in edges))<1e-8:
        raise ValueError('polygon must have positive area')
    return points


def distance_to_segment(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy)))
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def contains(points,p,margin=0.):
    inside=False
    for a,b in zip(points,points[1:]+points[:1]):
        if distance_to_segment(p,a,b)<=margin+1e-10:return True
        if (a[1]>p[1]) != (b[1]>p[1]) and p[0] < (b[0]-a[0])*(p[1]-a[1])/(b[1]-a[1])+a[0]:inside=not inside
    return inside
