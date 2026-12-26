from pathlib import Path
import math
from city_drive_lab.routing import CLEARANCE, RoadNetwork, obstacles_from_world, project, lengths, pursuit

WORLD = Path(__file__).resolve().parents[1] / "worlds/city_block_3x3.world"


def test_default_mission():
    network = RoadNetwork(obstacles_from_world(WORLD))
    path = network.route((-42,-31.75,0),(-28.25,12))
    assert math.dist(path[0],(-42,-31.75)) < 0.1
    assert math.dist(path[-1],(-28.25,12)) < 0.1
    assert lengths(path)[-1] > 40
    assert project(path,*path[10])[0] < 1e-8


def test_static_obstacle_edges_are_excluded():
    boxes = obstacles_from_world(WORLD)
    network = RoadNetwork(boxes)
    for edge in network.edges:
        for x,y in edge.points:
            assert all(abs(x-bx) >= hx+CLEARANCE or abs(y-by) >= hy+CLEARANCE
                       for bx,by,hx,hy in boxes)


def test_unreachable_goal():
    network = RoadNetwork(obstacles_from_world(WORLD))
    try:
        network.route((-42,-31.75,0),(200,200))
    except ValueError:
        return
    raise AssertionError("Off-map goal should be rejected")


def test_steering_constraint():
    w = pursuit(0,0,0,(0,1),2)
    assert abs(w) <= 2*math.tan(0.55)/0.53 + 1e-9


def test_blocked_south_lane_takes_detour():
    network = RoadNetwork(obstacles_from_world(WORLD))
    route = network.route((-42,-31.75,0),(42,-31.75))
    assert lengths(route)[-1] > 100
    assert max(y for x,y in route) > -25
