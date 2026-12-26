"""Directed lanes for a curved boulevard and one stop-controlled junction."""
from dataclasses import dataclass
from heapq import heappop, heappush
from math import atan2, cos, hypot, pi, sin, sqrt, tan
import xml.etree.ElementTree as ET

WIDTH = 3.5
MEDIAN = 3.0
WHEELBASE = 2.65
MAX_STEER = 0.55
CAR_LENGTH = 4.2
CAR_WIDTH = 1.8
CAR_HEIGHT = 1.5
REAR_OVERHANG = 0.85
FRONT = CAR_LENGTH - REAR_OVERHANG
MARGIN = 0.5
ANCHORS = ((-180, -14), (-125, 10), (-85, 0), (-40, 0),
           (40, 0), (85, 0), (130, -12), (180, 8))
MAIN_STATIONS = (-180, -125, -85, -72, -60, -40, -14, 14, 40, 60, 72, 85, 130, 180)
DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))


def distance(a, b):
    return hypot(a[0]-b[0], a[1]-b[1])


def smooth(t):
    return 10*t**3-15*t**4+6*t**5


def reference(x):
    """Boulevard centerline height and slope, with continuous curvature."""
    for (a, ya), (b, yb) in zip(ANCHORS, ANCHORS[1:]):
        if a <= x <= b:
            t = (x-a)/(b-a)
            return ya+(yb-ya)*smooth(t), (yb-ya)*30*t*t*(1-t)**2/(b-a)
    raise ValueError("Station outside boulevard")


def offset(lane):
    # Lane 0 is the curb lane, lane 1 is the median lane.
    return MEDIAN + WIDTH*(1.5 if lane == 0 else 0.5)


def main_point(x, direction, lane_offset):
    y, slope = reference(x)
    norm = hypot(1, slope)
    return x+direction*slope*lane_offset/norm, y-direction*lane_offset/norm


def line(a, b, step=0.25):
    n = max(1, int(distance(a, b)/step)+1)
    return [(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n) for i in range(n+1)]


def curve(a, b, incoming, outgoing):
    if incoming == outgoing:
        return line(a, b)
    h = distance(a, b)*0.3905
    c = (a[0]+h*incoming[0], a[1]+h*incoming[1])
    d = (b[0]-h*outgoing[0], b[1]-h*outgoing[1])
    n = max(8, int((distance(a,c)+distance(c,d)+distance(d,b))/0.25))
    return [tuple((1-t)**3*a[k]+3*(1-t)**2*t*c[k]+3*(1-t)*t*t*d[k]+t**3*b[k]
                  for k in (0,1)) for t in (i/n for i in range(n+1))]


def lengths(points):
    result = [0.0]
    for a, b in zip(points, points[1:]):
        result.append(result[-1]+distance(a,b))
    return result


def project(points, x, y, first=0, last=None):
    best = (float("inf"), 0.0, 0, 0.0)
    s = 0.0
    for i, (a,b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        size = hypot(dx,dy)
        if size < 1e-9:
            continue
        if i >= first and (last is None or i <= last):
            t = max(0.0,min(1.0,((x-a[0])*dx+(y-a[1])*dy)/(size*size)))
            d = hypot(x-a[0]-t*dx,y-a[1]-t*dy)
            if d < best[0]:
                best = d,s+t*size,i,atan2(dy,dx)
        s += size
    return best


def point_at(points, s):
    if s <= 0:
        return points[0]
    for a,b in zip(points, points[1:]):
        d = distance(a,b)
        if d > 1e-9 and s <= d:
            return a[0]+(b[0]-a[0])*s/d, a[1]+(b[1]-a[1])*s/d
        s -= d
    return points[-1]


def cut(points, start, end):
    result, s = [point_at(points,start)], 0.0
    for a,b in zip(points,points[1:]):
        s += distance(a,b)
        if start < s < end:
            result.append(b)
    result.append(point_at(points,end))
    return result


def obstacles_from_world(path):
    boxes = []
    for model in ET.parse(path).findall(".//world/model"):
        if not model.get("name","").startswith("obs_"):
            continue
        pose = list(map(float,model.findtext("pose").split()))
        size = list(map(float,model.findtext(".//collision/geometry/box/size").split()))
        yaw, hx, hy = pose[5], size[0]/2, size[1]/2
        boxes.append((pose[0],pose[1],abs(cos(yaw))*hx+abs(sin(yaw))*hy,
                      abs(sin(yaw))*hx+abs(cos(yaw))*hy))
    return boxes


def pedestrian_positions(path):
    return [tuple(map(float,m.findtext("pose").split()[:2]))
            for m in ET.parse(path).findall(".//world/model")
            if m.get("name","").startswith("obs_ped_")]


def overlaps(x, y, yaw, box, margin=MARGIN):
    """Separating-axis test of the car footprint and a world-aligned obstacle."""
    bx,by,hx,hy = box
    u, v = (cos(yaw),sin(yaw)), (-sin(yaw),cos(yaw))
    center = (x+u[0]*(FRONT-REAR_OVERHANG)/2, y+u[1]*(FRONT-REAR_OVERHANG)/2)
    delta = bx-center[0], by-center[1]
    for ax,ay in ((1,0),(0,1),u,v):
        separation = abs(delta[0]*ax+delta[1]*ay)
        car_radius = CAR_LENGTH/2*abs(u[0]*ax+u[1]*ay)+CAR_WIDTH/2*abs(v[0]*ax+v[1]*ay)
        box_radius = hx*abs(ax)+hy*abs(ay)
        if separation > car_radius+box_radius+margin:
            return False
    return True


@dataclass
class Edge:
    start: tuple
    end: tuple
    points: list
    length: float
    kind: str


class RoadNetwork:
    def __init__(self, obstacles=()):
        self.obstacles = obstacles
        self.edges, self.outgoing = [], {}
        # The intersection replaces the boulevard interval [-14,14].
        for direction in (1,-1):
            for lane in (0,1):
                stations = MAIN_STATIONS if direction == 1 else MAIN_STATIONS[::-1]
                for a,b in zip(stations,stations[1:]):
                    if {a,b} == {-14,14}:
                        continue
                    start,end = ("main",direction,lane,a),("main",direction,lane,b)
                    self.add(start,end,self.main_segment(a,b,direction,lane,lane),"lane")
                    near_opening = any(min(a,b) < hi and max(a,b) > lo
                                       for lo,hi in ((-72,-48),(48,72)))
                    if abs(b-a) >= 18 and not near_opening:
                        end = ("main",direction,1-lane,b)
                        self.add(start,end,self.main_segment(a,b,direction,lane,1-lane),"change")
        # Side street and junction approaches use the same median and lane widths.
        for d in (1,-1):
            for lane in (0,1):
                a,b = (-70,-14) if d == 1 else (70,14)
                x = d*offset(lane)
                self.add(("side",d,lane,a),("side",d,lane,b),line((x,a),(x,b)),"lane")
                a,b = (14,70) if d == 1 else (-14,-70)
                self.add(("side",d,lane,a),("side",d,lane,b),line((x,a),(x,b)),"lane")
        def port(direction, lane, incoming):
            dx,dy = direction
            return (-14*dx+dy*offset(lane), -14*dy-dx*offset(lane)) if incoming else (
                14*dx+dy*offset(lane), 14*dy-dx*offset(lane))
        def node(d, lane, incoming):
            dx,dy = d
            if dx:
                return ("main",dx,lane,-14*dx if incoming else 14*dx)
            return ("side",dy,lane,-14*dy if incoming else 14*dy)
        for a in DIRECTIONS:
            for b in DIRECTIONS:
                if a == b:
                    lanes = (0,1)
                elif b == (a[1],-a[0]):
                    lanes = (0,)
                elif b == (-a[1],a[0]):
                    lanes = (1,)
                else:
                    continue
                for lane in lanes:
                    self.add(node(a,lane,True),node(b,lane,False),
                             curve(port(a,lane,True),port(b,lane,False),a,b),"junction")
        # U-turns are permitted only at the two marked median openings.
        for direction,x in ((1,60),(-1,-60)):
            radius = offset(1)
            angle = -pi/2 if direction == 1 else pi/2
            points = [(x+radius*cos(t),radius*sin(t))
                      for t in (angle+pi*i/64 for i in range(65))]
            self.add(("main",direction,1,x),("main",-direction,1,x),points,"uturn")

    @staticmethod
    def main_segment(a,b,d,la,lb):
        n = max(2,int(abs(b-a)/0.25))
        return [main_point(a+(b-a)*t,d,offset(la)+(offset(lb)-offset(la))*
                           smooth(max(0.0,min(1.0,(t-0.2)/0.55))))
                for t in (i/n for i in range(n+1))]

    def add(self, start, end, points, kind):
        # Whole maneuvers must be clear. Straight lane fragments remain usable
        # for goals before or after a parked vehicle.
        clear = []
        for i,p in enumerate(points):
            a,b = points[max(0,i-1)],points[min(len(points)-1,i+1)]
            yaw = atan2(b[1]-a[1],b[0]-a[0])
            clear.append(not any(overlaps(*p,yaw,box) for box in self.obstacles))
        if kind in ("change","uturn","junction") and not all(clear):
            return
        i = 0
        while i < len(points):
            if not clear[i]:
                i += 1
                continue
            j = i
            while j+1 < len(points) and clear[j+1]:
                j += 1
            if j > i:
                u = start if i == 0 else ("cut",start,end,i)
                v = end if j == len(points)-1 else ("cut",start,end,j)
                part = points[i:j+1]
                edge = Edge(u,v,part,lengths(part)[-1],kind)
                self.edges.append(edge)
                self.outgoing.setdefault(u,[]).append(edge)
            i = j+1

    def shortest(self, start, goal):
        queue = [(0.0,repr(start),start)]
        costs, previous = {start: 0.0}, {}
        while queue:
            cost,_,node = heappop(queue)
            if cost > costs[node]:
                continue
            if node == goal:
                edges = []
                while node != start:
                    edge = previous[node]
                    edges.append(edge)
                    node = edge.start
                return cost,edges[::-1]
            for edge in self.outgoing.get(node,[]):
                penalty = 18 if edge.kind == "change" else 25 if edge.kind == "uturn" else 0
                new = cost+edge.length+penalty
                if new < costs.get(edge.end,float("inf")):
                    costs[edge.end],previous[edge.end] = new,edge
                    heappush(queue,(new,repr(edge.end),edge.end))
        return None

    def candidates(self, x, y, yaw=None):
        found = []
        for edge in self.edges:
            if edge.kind in ("change","uturn"):
                continue
            d,s,_,heading = project(edge.points,x,y)
            alignment = 0 if yaw is None else 1-cos(heading-yaw)
            if d <= 2 and alignment < 0.35:
                found.append((d+alignment,s,edge))
        found.sort(key=lambda v: v[0])
        return [v for v in found[:8] if v[0] <= found[0][0]+0.3] if found else []

    def route(self, start, goal):
        starts,goals = self.candidates(*start),self.candidates(*goal)
        best, path = float("inf"),None
        for sd,ss,se in starts:
            for gd,gs,ge in goals:
                if se is ge and gs >= ss:
                    candidate,cost = cut(se.points,ss,gs),gs-ss
                else:
                    middle = self.shortest(se.end,ge.start)
                    if middle is None:
                        continue
                    cost,edges = middle
                    cost += se.length-ss+gs
                    candidate = cut(se.points,ss,se.length)
                    for edge in edges:
                        candidate.extend(edge.points[1:])
                    candidate.extend(cut(ge.points,0,gs)[1:])
                cost += 10*(sd+gd)
                if cost < best:
                    best,path = cost,candidate
        if path is None:
            raise ValueError("No connected legal lane route near the requested poses")
        clean = [path[0]]
        for p in path[1:]:
            if distance(p,clean[-1]) > 1e-6:
                clean.append(p)
        if len(clean) < 2:
            raise ValueError("Goal is too close to start")
        return clean


def stop_positions(path):
    """Stop before the junction crosswalk and at median-opening yield lines."""
    stops = []
    for d in DIRECTIONS:
        for lane in (0,1):
            dx,dy = d
            x,y = -17.5*dx+dy*offset(lane), -17.5*dy-dx*offset(lane)
            dist,s,_,heading = project(path,x,y)
            if dist < 0.25 and cos(heading-atan2(dy,dx)) > 0.98:
                stop = s-FRONT-0.3
                if 0.5 < stop < lengths(path)[-1]-0.2:
                    stops.append(stop)
    for d,x in ((1,60),(-1,-60)):
        y = -d*offset(1)
        dist,s,i,heading = project(path,x,y)
        ahead = point_at(path,s+4)
        if dist < 0.25 and cos(heading-(0 if d == 1 else pi)) > 0.98:
            # Only stop here when the route actually enters the U-turn.
            if abs(ahead[1]-y) > 0.5:
                stop = s-FRONT-0.3
                if 0.5 < stop < lengths(path)[-1]-0.2:
                    stops.append(stop)
    return sorted(set(round(s,3) for s in stops))


def speed_profile(path, maximum):
    """Limit lateral acceleration and brake ahead of bends."""
    limits = [maximum]*len(path)
    for i in range(1,len(path)-1):
        a,b,c = path[i-1:i+2]
        cross = abs((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))
        denominator = distance(a,b)*distance(b,c)*distance(c,a)
        curvature = 2*cross/denominator if denominator > 1e-9 else 0
        limits[i] = min(maximum,sqrt(1.2/max(curvature,1e-6)))
    for i in range(len(path)-2,-1,-1):
        limits[i] = min(limits[i],sqrt(limits[i+1]**2+2*0.9*distance(path[i],path[i+1])))
    return limits


def pursuit(x, y, yaw, target, speed, wheelbase=WHEELBASE, max_steer=MAX_STEER):
    dx,dy = target[0]-x,target[1]-y
    d2 = dx*dx+dy*dy
    curvature = 2*(-sin(yaw)*dx+cos(yaw)*dy)/d2 if d2 > 1e-8 else 0
    limit = tan(max_steer)/wheelbase
    return speed*max(-limit,min(limit,curvature))
