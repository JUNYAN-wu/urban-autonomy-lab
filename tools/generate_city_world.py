"""Generate the boulevard SDF using the same geometry as the planner."""
from pathlib import Path
import math
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"src/city_drive_lab"))
from city_drive_lab.routing import main_point, reference, offset, CAR_LENGTH, CAR_WIDTH, CAR_HEIGHT

WORLD = ROOT/"src/city_drive_lab/worlds/city_block_3x3.world"
ASPHALT = "0.23 0.26 0.30 1"
WHITE = "0.92 0.92 0.86 1"
YELLOW = "0.95 0.72 0.12 1"
CURB = "0.57 0.56 0.51 1"
GREEN = "0.34 0.47 0.29 1"


def text(parent, tag, value):
    ET.SubElement(parent, tag).text = str(value)


def vector(values):
    return " ".join(f"{v:.6f}" for v in values)


def model(world, name, pose=(0,0,0,0,0,0)):
    m = ET.SubElement(world, "model", name=name)
    text(m, "static", "true")
    text(m, "pose", vector(pose))
    return ET.SubElement(m, "link", name="link")


def shape(link, name, kind, size):
    geometry = ET.SubElement(link, "geometry")
    item = ET.SubElement(geometry, kind)
    if kind == "box":
        text(item, "size", vector(size))
    elif kind == "sphere":
        text(item, "radius", size[0])


def visual(link, name, pose, size, color, kind="box"):
    v = ET.SubElement(link, "visual", name=name)
    text(v, "pose", vector(pose))
    shape(v, name, kind, size)
    material = ET.SubElement(v, "material")
    text(material, "ambient", color)
    text(material, "diffuse", color)


def strip(link, name, a, b, width, height, z, color, overlap=0.0):
    x,y = (a[0]+b[0])/2, (a[1]+b[1])/2
    length = math.dist(a,b)+overlap
    visual(link, name, (x,y,z,0,0,math.atan2(b[1]-a[1],b[0]-a[0])),
           (length,width,height), color)


def add_actor(world, name, xy, yaw, size, parts):
    link = model(world,name,(*xy,size[2]/2,0,0,yaw))
    collision = ET.SubElement(link,"collision",name="footprint")
    shape(collision,"footprint","box",size)
    for i,(kind,dim,pose,color) in enumerate(parts):
        visual(link,f"part_{i}",pose,dim,color,kind)


def main():
    root = ET.Element("sdf",version="1.6")
    world = ET.SubElement(root,"world",name="urban_boulevard")
    scene = ET.SubElement(world,"scene")
    text(scene,"ambient","0.65 0.65 0.65 1")
    text(scene,"background","0.65 0.70 0.76 1")
    text(scene,"shadows","0")
    light = ET.SubElement(world,"light",name="sun",type="directional")
    text(light,"cast_shadows","0")
    text(light,"pose","0 0 25 0 -0.35 0")
    text(light,"diffuse","0.9 0.9 0.9 1")
    text(light,"direction","-0.3 0.2 -1")
    physics = ET.SubElement(world,"physics",name="default",type="ode",default="1")
    text(physics,"max_step_size","0.005")
    text(physics,"real_time_update_rate","200")
    text(world,"gravity","0 0 -9.8")
    ground = model(world,"ground")
    for tag in ("collision","visual"):
        g = ET.SubElement(ET.SubElement(ground,tag,name=tag),"geometry")
        plane = ET.SubElement(g,"plane")
        text(plane,"normal","0 0 1")
        text(plane,"size","600 400")
    road = model(world,"road_surface")
    median = model(world,"median_islands")
    walk = model(world,"sidewalk_surface")
    paint = model(world,"lane_paint")
    def mp(x, off):
        return main_point(x,1,off)
    stations = list(range(-180,181,3))
    for i,(a,b) in enumerate(zip(stations,stations[1:])):
        strip(road,f"main_{i}",mp(a,0),mp(b,0),20,0.025,0.012,ASPHALT,0.22)
    # The crossing street is straight. The intersection surface sits just above it.
    strip(road,"side",(0,-70),(0,70),20,0.02,0.009,ASPHALT)
    strip(road,"junction",(-14,0),(14,0),28,0.02,0.027,ASPHALT)
    # Islands leave the junction and two signed U-turn openings clear.
    for i,(a,b) in enumerate(zip(stations,stations[1:])):
        mid = (a+b)/2
        if abs(mid) < 14 or 54 <= abs(mid) <= 72:
            continue
        strip(median,f"main_{i}",mp(a,0),mp(b,0),5.8,0.18,0.10,GREEN,0.12)
    for i,(a,b) in enumerate(((-70,-14),(14,70))):
        strip(median,f"side_{i}",(0,a),(0,b),5.8,0.18,0.10,GREEN)
    # Sidewalks and edge lines stop before the intersection.
    for side in (-1,1):
        for i,(a,b) in enumerate(zip(stations,stations[1:])):
            if abs((a+b)/2) < 14:
                continue
            strip(walk,f"main_{side}_{i}",mp(a,side*11.3),mp(b,side*11.3),
                  2.5,0.12,0.065,CURB,0.12)
            strip(paint,f"edge_{side}_{i}",mp(a,side*9.8),mp(b,side*9.8),
                  0.12,0.008,0.045,WHITE,0.05)
        for i,(a,b) in enumerate(((-70,-14),(14,70))):
            strip(walk,f"side_{side}_{i}",(side*11.3,a),(side*11.3,b),2.5,0.12,0.065,CURB)
            strip(paint,f"sideedge_{side}_{i}",(side*9.8,a),(side*9.8,b),0.12,0.008,0.045,WHITE)
        for i,x in enumerate(range(-179,178,6)):
            if abs(x) < 27 or 47 <= abs(x) <= 74:
                continue
            strip(paint,f"dash_{side}_{i}",mp(x,side*6.5),mp(x+3,side*6.5),
                  0.12,0.008,0.045,WHITE)
        for i,(a,b) in enumerate(((-74,-47),(-26,-14),(14,26),(47,74))):
            strip(paint,f"solid_{side}_{i}",mp(a,side*6.5),mp(b,side*6.5),
                  0.12,0.008,0.045,WHITE)
        for i,y in enumerate(range(-69,67,6)):
            if abs(y) < 18:
                continue
            strip(paint,f"sidedash_{side}_{i}",(side*6.5,y),(side*6.5,y+3),
                  0.12,0.008,0.045,WHITE)
    for direction in (-1,1):
        # Stop bars and zebra crossings on every approach.
        x = direction*17.5
        strip(paint,f"stopx_{direction}",(x,direction*3.1),(x,direction*9.8),0.35,0.01,0.05,WHITE)
        y = direction*17.5
        strip(paint,f"stopy_{direction}",(-direction*3.1,y),(-direction*9.8,y),0.35,0.01,0.05,WHITE)
        for k in range(9):
            off = 3.3+k*0.78
            strip(paint,f"crossx_{direction}_{k}",(direction*10.5,direction*off),
                  (direction*13.5,direction*off),0.42,0.01,0.05,WHITE)
            strip(paint,f"crossy_{direction}_{k}",(-direction*off,direction*10.5),
                  (-direction*off,direction*13.5),0.42,0.01,0.05,WHITE)
    # Yellow lines delineate the two permitted U-turn openings.
    for d in (1,-1):
        x = d*60
        strip(paint,f"yield_{d}",(x,-d*3.15),(x,-d*6.35),0.30,0.01,0.05,YELLOW)
        for k in range(3):
            a = d*(48+k*2)
            strip(paint,f"turnguide_{d}_{k}",mp(a,-d*4.75),mp(a+d*0.8,-d*4.75),
                  0.18,0.01,0.05,YELLOW)
        # U-shaped pavement arrow on the median lane before each opening.
        def local(u,v):
            return (d*50+d*u, -d*4.75+d*v)
        arrow = [(-1.8,-0.6),(0.3,-0.6)]
        arrow += [(0.3+0.6*math.cos(t),0.6*math.sin(t))
                  for t in (-math.pi/2+math.pi*i/12 for i in range(1,13))]
        arrow += [(-1.2,0.6)]
        strokes = list(zip(arrow,arrow[1:]))
        strokes += [((-1.2,0.6),(-0.6,0.15)),((-1.2,0.6),(-0.6,1.05))]
        for i,(a,b) in enumerate(strokes):
            strip(paint,f"uturn_arrow_{d}_{i}",local(*a),local(*b),0.14,0.01,0.055,WHITE)
    blue, glass, tire = "0.12 0.35 0.75 1", "0.23 0.36 0.44 1", "0.08 0.09 0.10 1"
    # All cars use the same 4.2 x 1.8 x 1.5 m envelope as the ego vehicle.
    parts = [("box",(4.2,1.8,0.65),(0,0,-0.30,0,0,0),blue),
             ("box",(2.15,1.65,0.65),(-0.2,0,0.35,0,0,0),glass)]
    for x in (-1.3,1.3):
        for y in (-0.82,0.82):
            parts.append(("box",(0.55,0.18,0.48),(x,y,-0.49,0,0,0),tire))
    for name,x,d in (("obs_car_1",-70,1),("obs_car_2",105,-1)):
        xy = main_point(x,d,offset(0))
        slope = reference(x)[1]
        yaw = math.atan(slope)+(0 if d == 1 else math.pi)
        add_actor(world,name,xy,yaw,(CAR_LENGTH,CAR_WIDTH,CAR_HEIGHT),parts)
    person = [
        ("sphere",(0.18,),(0,0,0.67,0,0,0),"0.78 0.55 0.38 1"),
        ("box",(0.32,0.44,0.62),(0,0,0.17,0,0,0),"0.95 0.48 0.12 1")]
    for side in (-1,1):
        person += [("box",(0.17,0.16,0.65),(0,side*0.12,-0.47,0,0,0),"0.18 0.22 0.30 1"),
                   ("box",(0.14,0.12,0.55),(0,side*0.29,0.14,0,0,0),"0.95 0.48 0.12 1")]
    add_actor(world,"obs_ped_1",mp(-35,11.3),0,(0.55,0.7,1.72),person)
    buildings = model(world,"b_blocks")
    for i,x in enumerate((-150,-100,-48,35,90,145)):
        for side in (-1,1):
            y = main_point(x,1,side*26)[1]
            if abs(x) < 25:
                continue
            visual(buildings,f"b_{i}_{side}",(x,y,4,0,0,0),(12,10,8),
                   "0.53 0.61 0.68 1")
    ET.indent(root,space="  ")
    ET.ElementTree(root).write(WORLD,encoding="utf-8",xml_declaration=True)


if __name__ == "__main__":
    main()
