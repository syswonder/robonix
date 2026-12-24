"""Best-effort straight chords on a successful NavFn path in the map frame."""
import math


def straighten(poses, grid, radius, now, timeout):
    if grid is None or grid.header.frame_id != 'map' or len(poses) < 3:
        return
    stamp = grid.header.stamp
    if not -.1 <= now - (stamp.sec + stamp.nanosec / 1e9) < timeout:
        return
    m = grid.info
    q = m.origin.orientation
    if (min(m.resolution, radius) <= 0 or len(grid.data) != m.width*m.height
            or max(abs(q.x), abs(q.y), abs(q.z), abs(abs(q.w)-1)) > 1e-6):
        return
    xy = [(p.pose.position.x, p.pose.position.y) for p in poses]
    if not all(math.isfinite(x) and math.isfinite(y) for x,y in xy):
        return
    res = m.resolution

    def free(a, b):
        # Enumerate cells intersecting the swept footprint. Inflated/unknown,
        # outside the map, or an uncertain corner cell: keep the NavFn path.
        ox, oy = m.origin.position.x, m.origin.position.y
        margin = radius + res / math.sqrt(2)
        dx, dy = b[0]-a[0], b[1]-a[1]
        norm = dx*dx+dy*dy
        x0,x1 = (math.floor(v/res) for v in (min(a[0],b[0])-ox-margin,max(a[0],b[0])-ox+margin))
        y0,y1 = (math.floor(v/res) for v in (min(a[1],b[1])-oy-margin,max(a[1],b[1])-oy+margin))
        if x0<0 or x1>=m.width or y0<0 or y1>=m.height:
            return False
        for row in range(y0,y1+1):
            for col in range(x0,x1+1):
                if grid.data[row*m.width+col] == 0:
                    continue
                x,y = ox+(col+.5)*res-a[0], oy+(row+.5)*res-a[1]
                f = min(1.,max(0.,(x*dx+y*dy)/norm))
                if math.hypot(x-f*dx,y-f*dy) <= margin:
                    return False
        return True

    # Preserve real bends even when the two legs are shorter than one cell.
    cuts = [0]
    for i in range(1,len(xy)-1):
        ax,ay = xy[i][0]-xy[i-1][0], xy[i][1]-xy[i-1][1]
        bx,by = xy[i+1][0]-xy[i][0], xy[i+1][1]-xy[i][1]
        if ax*bx+ay*by <= 0:
            cuts.append(i)
    cuts.append(len(xy)-1)
    for start,end in zip(cuts,cuts[1:]):
        i = start
        while i+1 < end:
            for j in range(min(end,i+64),i+1,-1):
                a,b = xy[i],xy[j]
                dx,dy = b[0]-a[0],b[1]-a[1]
                length = math.hypot(dx,dy)
                if length < res:
                    continue
                projected = [((x-a[0])*dx+(y-a[1])*dy)/length for x,y in xy[i:j+1]]
                if (any(v < u-1e-8 for u,v in zip(projected,projected[1:])) or
                        any(abs((x-a[0])*dy-(y-a[1])*dx)/length > res for x,y in xy[i+1:j]) or
                        not free(a,b)):
                    continue
                yaw = math.atan2(dy,dx)
                for k in range(i,j):
                    p = poses[k].pose
                    if k != i:
                        f = (k-i)/(j-i)
                        p.position.x,p.position.y = a[0]+f*dx,a[1]+f*dy
                    p.orientation.x = p.orientation.y = 0.
                    p.orientation.z,p.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
                i = j
                break
            else:
                i += 1
