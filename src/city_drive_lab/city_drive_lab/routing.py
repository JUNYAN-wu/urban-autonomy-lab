"""Directed lane graph for the 3x3 city scene."""
from dataclasses import dataclass
from heapq import heappop, heappush
from math import atan2, cos, hypot, sin, tan
import xml.etree.ElementTree as ET

CENTERS = (-30.0, 0.0, 30.0)
DIRECTIONS = ((1, 0), (0, 1), (-1, 0), (0, -1))
PORT = 6.0
LANE = 1.75
CLEARANCE = 1.1


def distance(a, b):
    return hypot(a[0]-b[0], a[1]-b[1])


def line(a, b):
    n = max(1, int(distance(a, b)/0.3)+1)
    return [(a[0]+(b[0]-a[0])*i/n, a[1]+(b[1]-a[1])*i/n) for i in range(n+1)]


def curve(a, b, incoming, outgoing):
    if incoming == outgoing:
        return line(a, b)
    h = distance(a, b)*0.39
    c = (a[0]+h*incoming[0], a[1]+h*incoming[1])
    d = (b[0]-h*outgoing[0], b[1]-h*outgoing[1])
    n = max(8, int((distance(a, c)+distance(c, d)+distance(d, b))/0.25))
    return [tuple((1-t)**3*a[k]+3*(1-t)**2*t*c[k]+3*(1-t)*t*t*d[k]+t**3*b[k]
                  for k in (0, 1)) for t in (i/n for i in range(n+1))]


def lengths(points):
    out = [0.0]
    for a, b in zip(points, points[1:]):
        out.append(out[-1]+distance(a, b))
    return out


def project(points, x, y, first=0, last=None):
    """Return distance, arc length, segment index and tangent heading."""
    best = (float("inf"), 0.0, 0, 0.0)
    s = 0.0
    for i, (a, b) in enumerate(zip(points, points[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        size = hypot(dx, dy)
        if size < 1e-9:
            continue
        if i >= first and (last is None or i <= last):
            t = max(0.0, min(1.0, ((x-a[0])*dx+(y-a[1])*dy)/(size*size)))
            d = hypot(x-a[0]-t*dx, y-a[1]-t*dy)
            if d < best[0]:
                best = (d, s+t*size, i, atan2(dy, dx))
        s += size
    return best


def point_at(points, s):
    if s <= 0:
        return points[0]
    for a, b in zip(points, points[1:]):
        d = distance(a, b)
        if d > 1e-9 and s <= d:
            t = s/d
            return (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
        s -= d
    return points[-1]


def cut(points, start, end):
    out = [point_at(points, start)]
    s = 0.0
    for a, b in zip(points, points[1:]):
        s += distance(a, b)
        if start < s < end:
            out.append(b)
    out.append(point_at(points, end))
    return out


def obstacles_from_world(path):
    root = ET.parse(path)
    boxes = []
    for model in root.findall(".//world/model"):
        if not model.get("name", "").startswith("obs_"):
            continue
        pose = list(map(float, model.findtext("pose").split()))
        size = list(map(float, model.findtext(".//collision/geometry/box/size").split()))
        if abs(pose[5]) > 1e-6:
            raise ValueError("Only axis-aligned obstacle boxes are supported")
        boxes.append((pose[0], pose[1], size[0]/2, size[1]/2))
    return boxes


@dataclass
class Edge:
    start: tuple
    end: tuple
    points: list
    length: float


class RoadNetwork:
    def __init__(self, obstacles=()):
        self.edges = []
        self.outgoing = {}
        self.obstacles = obstacles
        ports = {}
        for x in CENTERS:
            for y in CENTERS:
                for d in DIRECTIONS:
                    offset = (d[1]*LANE, -d[0]*LANE)
                    for side, sign in (("in", -1), ("out", 1)):
                        key = (x, y, d, side)
                        ports[key] = (x+offset[0]+sign*PORT*d[0], y+offset[1]+sign*PORT*d[1])
                for a in DIRECTIONS:
                    for b in DIRECTIONS:
                        if a[0] == -b[0] and a[1] == -b[1]:
                            continue
                        start, end = (x,y,a,"in"), (x,y,b,"out")
                        self.add(start, end, curve(ports[start], ports[end], a, b))
        for d in DIRECTIONS:
            for cross in CENTERS:
                ordered = sorted(CENTERS, reverse=(d[0]+d[1] < 0))
                centers = [(v,cross) if d[0] else (cross,v) for v in ordered]
                offset = (d[1]*LANE, -d[0]*LANE)
                first, last = centers[0], centers[-1]
                boundary_a = ((-58*d[0] if d[0] else cross)+offset[0], (cross if d[0] else -58*d[1])+offset[1])
                boundary_b = ((58*d[0] if d[0] else cross)+offset[0], (cross if d[0] else 58*d[1])+offset[1])
                key_a, key_b = ("boundary_start",d,cross), ("boundary_end",d,cross)
                entry = (*first,d,"in")
                self.add(key_a, entry, line(boundary_a, ports[entry]))
                for a,b in zip(centers, centers[1:]):
                    u,v = (*a,d,"out"), (*b,d,"in")
                    self.add(u,v,line(ports[u],ports[v]))
                exit_key = (*last,d,"out")
                self.add(exit_key,key_b,line(ports[exit_key],boundary_b))

    def add(self, start, end, points):
        # Inflate static boxes by a conservative vehicle clearance.
        if any(abs(x-bx) < hx+CLEARANCE and abs(y-by) < hy+CLEARANCE
               for x,y in points for bx,by,hx,hy in self.obstacles):
            return
        edge = Edge(start,end,points,lengths(points)[-1])
        self.edges.append(edge)
        self.outgoing.setdefault(start, []).append(edge)

    def shortest(self, start, goal):
        queue = [(0.0, repr(start), start)]
        costs, previous = {start: 0.0}, {}
        while queue:
            cost, _, node = heappop(queue)
            if cost > costs[node]:
                continue
            if node == goal:
                result = []
                while node != start:
                    edge = previous[node]
                    result.append(edge)
                    node = edge.start
                return cost, result[::-1]
            for edge in self.outgoing.get(node, []):
                new = cost+edge.length
                if new < costs.get(edge.end, float("inf")):
                    costs[edge.end], previous[edge.end] = new, edge
                    heappush(queue, (new, repr(edge.end), edge.end))
        return None

    def candidates(self, x, y, yaw=None):
        found = []
        for edge in self.edges:
            d,s,_,heading = project(edge.points,x,y)
            alignment = 0.0 if yaw is None else 1-cos(heading-yaw)
            if yaw is not None and alignment > 0.5:
                continue
            found.append((d+alignment*0.6, d, s, edge))
        found.sort(key=lambda item: item[0])
        return [v for v in found[:8] if v[1] <= 2.0 and v[0] <= found[0][0]+0.35] if found else []

    def route(self, start, goal):
        starts = self.candidates(*start)
        goals = self.candidates(*goal)
        best_cost, best_path = float("inf"), None
        for _,sd,ss,se in starts:
            for _,gd,gs,ge in goals:
                if se is ge and gs >= ss:
                    path = cut(se.points,ss,gs)
                    cost = gs-ss
                else:
                    middle = self.shortest(se.end,ge.start)
                    if middle is None:
                        continue
                    cost, edges = middle
                    cost += se.length-ss+gs
                    path = cut(se.points,ss,se.length)
                    for edge in edges:
                        path.extend(edge.points[1:])
                    path.extend(cut(ge.points,0,gs)[1:])
                cost += 10*(sd+gd)
                if cost < best_cost:
                    best_cost, best_path = cost, path
        if best_path is None:
            raise ValueError("No connected lane route near the requested poses")
        clean = [best_path[0]]
        for p in best_path[1:]:
            if distance(p,clean[-1]) > 1e-6:
                clean.append(p)
        if len(clean) < 2:
            raise ValueError("Goal is too close to start")
        return clean


def pursuit(x, y, yaw, target, speed, wheelbase=0.53, max_steer=0.55):
    dx, dy = target[0]-x, target[1]-y
    d2 = dx*dx+dy*dy
    curvature = 2*(-sin(yaw)*dx+cos(yaw)*dy)/d2 if d2 > 1e-8 else 0.0
    limit = tan(max_steer)/wheelbase
    return speed*max(-limit, min(limit,curvature))
