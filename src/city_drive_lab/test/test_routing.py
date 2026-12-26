import math
from pathlib import Path
import xml.etree.ElementTree as ET

from city_drive_lab.routing import (
    CAR_HEIGHT, CAR_LENGTH, CAR_WIDTH, MAX_STEER, WHEELBASE, RoadNetwork,
    distance, lengths, main_point, obstacles_from_world, offset, overlaps,
    pedestrian_positions, point_at, pursuit, reference, speed_profile, stop_positions,
)

WORLD = Path(__file__).resolve().parents[1]/"worlds/city_block_3x3.world"
CAR = Path(__file__).resolve().parents[1]/"models/car.sdf"


def start():
    return (*main_point(-150,1,offset(0)), math.atan(reference(-150)[1]))


def test_default_route_uses_uturn_and_avoids_parked_car():
    boxes = obstacles_from_world(WORLD)
    network = RoadNetwork(boxes)
    path = network.route(start(),(-30,8.25))
    assert max(x for x,y in path) > 64
    assert distance(path[-1],(-30,8.25)) < 0.1
    assert lengths(path)[-1] < 350
    for i,p in enumerate(path):
        a,b = path[max(0,i-1)],path[min(len(path)-1,i+1)]
        yaw = math.atan2(b[1]-a[1],b[0]-a[0])
        assert not any(overlaps(*p,yaw,box) for box in boxes)
    assert len(stop_positions(path)) >= 3


def test_uturn_only_at_signed_openings():
    network = RoadNetwork()
    turns = [e for e in network.edges if e.kind == "uturn"]
    assert len(turns) == 2
    for edge in turns:
        assert abs(edge.start[-1]) == 60
        assert edge.start[2] == edge.end[2] == 1
        assert edge.start[1] == -edge.end[1]
        assert abs(edge.length-math.pi*offset(1)) < 0.01
        assert offset(1) > WHEELBASE/math.tan(MAX_STEER)


def test_curve_speed_and_steering():
    network = RoadNetwork(obstacles_from_world(WORLD))
    path = network.route(start(),(-30,8.25))
    speeds = speed_profile(path,5)
    assert len(speeds) == len(path)
    assert min(speeds) < 3
    assert abs(pursuit(0,0,0,(0,1),5)) <= 5*math.tan(MAX_STEER)/WHEELBASE+1e-9
    assert distance(point_at(path,0),path[0]) < 1e-8


def test_blocked_goal_rejected():
    boxes = obstacles_from_world(WORLD)
    network = RoadNetwork(boxes)
    try:
        network.route(start(),boxes[0][:2])
    except ValueError:
        return
    raise AssertionError("A parked vehicle cannot be a goal")


def test_vehicle_dimensions_match():
    size = list(map(float,ET.parse(CAR).findtext(".//collision/geometry/box/size").split()))
    assert size == [CAR_LENGTH,CAR_WIDTH,CAR_HEIGHT]
    models = ET.parse(WORLD).findall(".//world/model")
    cars = [m for m in models if m.get("name","").startswith("obs_car_")]
    assert len(cars) == 2
    for car in cars:
        assert list(map(float,car.findtext(".//collision/geometry/box/size").split())) == size
    assert len(pedestrian_positions(WORLD)) == 1
