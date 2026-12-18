"""Road-following motion primitives for 2D animation renderers.

Coordinates are shot-specific ground-centre points (screen pixels) and measured
character scale relative to the foreground reference. Draw these on the actual
background road, not on an arbitrary horizontal line. The renderer consumes the
result's root, facing, scale and explicit two-foot positions. This is a motion
primitive, not a renderer: final character rigs must bind their legs to the feet.
"""
from dataclasses import dataclass
import math
from bisect import bisect_left

@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    scale: float

def mix(a,b,t): return a+(b-a)*t

def smooth(t): return t*t*(3-2*t)

class Road:
    def __init__(self, points, samples_per_segment=48):
        if len(points)<2 or samples_per_segment<2 or any(not all(math.isfinite(v) for v in (p.x,p.y,p.scale)) or p.scale<=0 for p in points):
            raise ValueError("need two or more ground points with positive scales")
        self.points=tuple(points)
        self.samples=[]
        # Catmull-Rom spline with endpoint duplication; annotate dense path
        # and verify it stays inside the drawn walkable road before production.
        def curve(a,b,c,d,t):
            return .5*((2*b)+(-a+c)*t+(2*a-5*b+4*c-d)*t*t+(-a+3*b-3*c+d)*t*t*t)
        for i in range(len(points)-1):
            a,b,c,d=points[max(0,i-1)],points[i],points[i+1],points[min(len(points)-1,i+2)]
            for k in range(samples_per_segment):
                t=k/samples_per_segment
                self.samples.append(Waypoint(curve(a.x,b.x,c.x,d.x,t),
                                             curve(a.y,b.y,c.y,d.y,t),
                                             mix(b.scale,c.scale,smooth(t))))
        self.samples.append(points[-1])
        # Distance measured in foreground-equivalent pixels, correcting for
        # perspective. A walker farther away advances fewer screen px/sec.
        self.distance=[0.]
        for a,b in zip(self.samples,self.samples[1:]):
            screen=math.hypot(b.x-a.x,b.y-a.y)
            self.distance.append(self.distance[-1]+screen/(.5*(a.scale+b.scale)))
        if self.distance[-1]<=0: raise ValueError("route has zero length")
        self.length=self.distance[-1]

    def at(self,s):
        s=max(0.,min(self.length,s))
        i=max(1,min(len(self.samples)-1,bisect_left(self.distance,s)))
        a,b=self.samples[i-1],self.samples[i]
        span=self.distance[i]-self.distance[i-1]
        t=(s-self.distance[i-1])/span if span else 0.
        return Waypoint(mix(a.x,b.x,t),mix(a.y,b.y,t),mix(a.scale,b.scale,t))

    def tangent(self,s):
        a=self.at(s-5); b=self.at(s+5)
        dx,dy=b.x-a.x,b.y-a.y; n=math.hypot(dx,dy)
        return (dx/n,dy/n) if n else (1.,0.)

    def ground(self,s,lateral=0.):
        p=self.at(s); tx,ty=self.tangent(s)
        return (p.x-ty*lateral*p.scale,p.y+tx*lateral*p.scale)

    def view(self,s):
        tx,ty=self.tangent(s)
        # Screen-space art direction cue; animator may override for a shot
        # if perspective is stylized. Never flip the entire character mid-step.
        horizontal="right" if tx>=0 else "left"
        if abs(ty)>.82: return "front" if ty>0 else "back"
        if abs(ty)>.35: return ("front_3q_" if ty>0 else "back_3q_")+horizontal
        return "profile_"+horizontal

def sample_walk(road,t,duration,step_length=62.,hip_width=12.,lift=13.,stance=.60):
    """Sample a walk with stationary stance feet and curved ground positions.

    t/duration controls total path traversal, speed can be shaped by the caller.
    step_length is foreground-equivalent distance of each footfall; this
    produces a scale-aware gait rather than sliding a character sprite.
    """
    if not all(math.isfinite(v) for v in (t,duration,step_length,hip_width,lift,stance)) or duration<=0 or step_length<=0 or hip_width<0 or lift<0 or not .5<=stance<1: raise ValueError("invalid gait")
    s=road.length*max(0.,min(1.,t/duration))
    g=road.at(s); cycle=2*step_length
    def foot(offset,lateral):
        # Each contact is a fixed ground point throughout stance.
        phase=(s+offset)/cycle
        k=math.floor(phase)
        q=phase-k
        plant=k*cycle-offset
        contact=plant+step_length*.35
        if q<stance:
            x,y=road.ground(contact,lateral)
            return {"x":x,"y":y,"planted":True,"contact_s":max(0.,min(road.length,contact))}
        u=(q-stance)/(1-stance)
        next_contact=contact+cycle
        a=road.ground(contact,lateral); b=road.ground(next_contact,lateral)
        # Swing follows ground spline (not a straight endpoint interpolation).
        swing_s=mix(contact,next_contact,smooth(u))
        x,y=road.ground(swing_s,lateral)
        foot_scale=road.at(swing_s).scale
        if abs(b[0]-a[0])+abs(b[1]-a[1])>1e-5:
            y-=lift*foot_scale*math.sin(math.pi*u)**2
        return {"x":x,"y":y,"planted":False,"contact_s":None}
    cx,cy=road.ground(s)
    l=foot(0.,-hip_width/2); r=foot(step_length,hip_width/2)
    # Root is explicitly ground-centred. Renderer uses foot locks to solve IK,
    # then adds subtle vertical hip bob (not whole-character levitation).
    return {"root_x":cx,"root_y":cy,"scale":g.scale,"view":road.view(s),
            "tangent":road.tangent(s),"left_foot":l,"right_foot":r,
            "distance":s,"hip_bob":2.5*g.scale*(1-math.cos(2*math.pi*s/step_length))/2}

def route_inside_mask(road,contains):
    """Quality gate: use a mask made from the actual background road."""
    return all(contains(p.x,p.y) for p in road.samples)

def _self_test():
    road=Road([Waypoint(115,565,1.0),Waypoint(320,520,.87),
               Waypoint(440,425,.65),Waypoint(590,405,.57),
               Waypoint(735,320,.37)])
    frames=[sample_walk(road,i/24,7.0) for i in range(169)]
    assert abs(frames[0]['root_x']-115)<1e-6 and abs(frames[-1]['root_y']-320)<1e-6
    assert frames[-1]['scale']<frames[0]['scale']
    assert len({f['view'] for f in frames})>=2
    assertions=0
    for a,b in zip(frames,frames[1:]):
        for name in ('left_foot','right_foot'):
            u,v=a[name],b[name]
            if u['planted'] and v['planted'] and u['contact_s']==v['contact_s']:
                assert math.hypot(u['x']-v['x'],u['y']-v['y'])<1e-7
                assertions+=1
    assert assertions>30
    assert route_inside_mask(road,lambda x,y:90<=x<=760 and 300<=y<=590)
    assert not route_inside_mask(road,lambda x,y:y>=480)
    print('PASS: curved route, endpoints, depth scale, changing facing, road mask,',assertions,'stance-foot lock checks')
if __name__=="__main__": _self_test()

__all__ = ["Road", "Waypoint", "sample_walk", "route_inside_mask"]
__version__ = "0.1.0"
