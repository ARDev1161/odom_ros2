"""Generate small self-contained common worlds; no external Fuel downloads.
Static layouts are shared by all robots. Actual spawn and route acceptance
must be verified separately in Gazebo, including X500 ceiling clearance.
"""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

NAMES=("calibration_arena","warehouse","office","outdoor_course")
def text(parent,tag,value):
    child=ET.SubElement(parent,tag);child.text=str(value);return child

def box(world,name,xyz,size,color,*,rotation=(0,0,0),collision=True,friction=None):
    m=ET.SubElement(world,"model",name=name)
    text(m,"static","true");text(m,"pose"," ".join(map(str,(*xyz,*rotation))))
    link=ET.SubElement(m,"link",name="link")
    for kind in (["collision","visual"] if collision else ["visual"]):
        item=ET.SubElement(link,kind,name=kind)
        geom=ET.SubElement(item,"geometry")
        text(ET.SubElement(geom,"box"),"size"," ".join(map(str,size)))
        if kind=="visual":
            material=ET.SubElement(item,"material")
            text(material,"ambient",color);text(material,"diffuse",color)
        elif friction is not None:
            ode=ET.SubElement(ET.SubElement(ET.SubElement(item,"surface"),"friction"),"ode")
            text(ode,"mu",friction);text(ode,"mu2",friction)

def build(name):
    if name not in NAMES: raise ValueError("unknown world")
    root=ET.Element("sdf",version="1.9");w=ET.SubElement(root,"world",name=name)
    p=ET.SubElement(w,"physics",name="physics",type="ignored")
    text(p,"max_step_size",0.002);text(p,"real_time_factor",1)
    for plugin,system in (("physics","Physics"),("user-commands","UserCommands"),
                          ("scene-broadcaster","SceneBroadcaster"),("sensors","Sensors"),
                          ("imu","Imu"),("navsat","NavSat")):
        node=ET.SubElement(w,"plugin",filename="gz-sim-"+plugin+"-system",name="gz::sim::systems::"+system)
        if plugin=="sensors":text(node,"render_engine","ogre2")
    coords=ET.SubElement(w,"spherical_coordinates")
    text(coords,"surface_model","EARTH_WGS84")
    text(coords,"latitude_deg",45);text(coords,"longitude_deg",20)
    text(coords,"elevation",100);text(coords,"heading_deg",0)
    scene=ET.SubElement(w,"scene");text(scene,"ambient","0.6 0.6 0.6 1");text(scene,"background","0.4 0.5 0.6 1")
    light=ET.SubElement(w,"light",name="sun",type="directional")
    text(light,"pose","0 0 10 0 0 0");text(light,"direction","0.2 -0.1 -1");text(light,"diffuse","0.9 0.9 0.9 1")
    grey="0.55 0.57 0.6 1"; wall="0.75 0.75 0.7 1"
    box(w,"floor",(0,0,-.1),(24,24,.2),grey,friction=1)
    # Sparse visual floor tiles; collision remains on the common floor.
    for i in range(-5,6):
        for j in range(-5,6):
            if (i+j)%2==0 and i<=0:
                box(w,f"tile_{i+5}_{j+5}",(i*.8,j*.8,.001),(.4,.4,.002),"0.18 0.22 0.25 1",collision=False)
    if name!="outdoor_course":
        for label,xyz,size in [
            ("north",(0,11,1.5),(22,.2,3)),("south",(0,-11,1.5),(22,.2,3)),
            ("east",(11,0,1.5),(.2,22,3)),("west",(-11,0,1.5),(.2,22,3))]:
            box(w,label,xyz,size,wall)
    if name=="calibration_arena":
        for i,(x,y,sx,sy) in enumerate([(5,3,1,2),(-5,4,2,1),(4,-5,1,1),(-6,-4,1,3)]):
            box(w,f"asymmetric_{i}",(x,y,.9),(sx,sy,1.8),"0.3 0.45 0.65 1")
    elif name=="warehouse":
        for i,x in enumerate([-7,-3,3,7]):
            for j,y in enumerate([-5,5]):
                box(w,f"shelf_{i}_{j}",(x,y,1.2),(1.2,5,2.4),"0.4 0.5 0.25 1")
    elif name=="office":
        # Partition segments leave wide central and side passages.
        for i,x in enumerate([-6,6]):
            box(w,f"partition_{i}",(x,3,1.5),(7,.15,3),wall)
        for i,(x,y) in enumerate([(-6,7),(6,7),(-5,-6),(5,-6)]):
            box(w,f"desk_{i}",(x,y,.4),(1.8,.8,.8),"0.5 0.32 0.2 1")
    else:
        # A gentle ramp, not a wheel-slip calibration claim.
        angle=math.radians(6)
        box(w,"ramp",(6,5,.24),(4,3,.1),"0.45 0.45 0.4 1",rotation=(0,-angle,0))
        # Thin raised patch with distinct friction; actual contact behavior
        # depends on the selected physics engine and wheel model.
        box(w,"low_friction_patch",(5,-4,.015),(4,3,.03),"0.25 0.5 0.7 1",friction=.1)
        for i,(x,y) in enumerate([(-8,-7),(-8,7),(9,0)]):
            box(w,f"landmark_{i}",(x,y,1),(1,1,2),"0.6 0.4 0.2 1")
    ET.indent(root)
    return ET.tostring(root,encoding="unicode",xml_declaration=True)+"\n"

def main():
    p=argparse.ArgumentParser();p.add_argument("--output",type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
    for name in NAMES:(a.output/(name+".sdf")).write_text(build(name))
if __name__=="__main__":main()
