"""Generate reproducible visual landmark panels in existing Gazebo geometry.

Only visual elements are added to wall/box links; no collision or sensor pose
is changed. The navigation stack never receives this scene geometry.
"""
from pathlib import Path
import random
import xml.etree.ElementTree as ET


def enrich(source, output, seed=37):
    tree = ET.parse(source)
    world = tree.getroot().find("world")
    rng = random.Random(seed)
    count = 0

    def panel(model, axis, plane, u_bounds, z_bounds, cols, rows):
        nonlocal count
        link = world.find(f"model[@name='{model}']/link")
        if link is None:
            raise ValueError(f"Missing surface {model}")
        u0,u1 = u_bounds
        z0,z1 = z_bounds
        du,dz = (u1-u0)/cols,(z1-z0)/rows
        for i in range(cols):
            for j in range(rows):
                u = u0+(i+.5+rng.uniform(-.12,.12))*du
                z = z0+(j+.5+rng.uniform(-.12,.12))*dz
                w,h = du*rng.uniform(.36,.79),dz*rng.uniform(.36,.79)
                xyz = (plane,u,z) if axis=="x" else (u,plane,z)
                size = (.002,w,h) if axis=="x" else (w,.002,h)
                v = ET.SubElement(link,"visual",{"name":f"observability_{count:04}"})
                ET.SubElement(v,"pose").text = " ".join(map(str,xyz))+" 0 0 0"
                box = ET.SubElement(ET.SubElement(v,"geometry"),"box")
                ET.SubElement(box,"size").text = " ".join(map(str,size))
                m=ET.SubElement(v,"material")
                shade=rng.choice((.025,.08,.20,.82,.97))
                color=f"{shade} {shade} {shade} 1"
                ET.SubElement(m,"ambient").text=color
                ET.SubElement(m,"diffuse").text=color
                count+=1

    # Coordinates are local to the original wall/box links, whose collision
    # dimensions are 0.15x4.8x1.2, 0.12x4.8x1.2, 6.6x0.12x1.2,
    # and 0.36x0.70x0.60 respectively. Offset 2 mm toward the room.
    panel("west_wall","x",.077,(-2.2,2.2),(-.54,.54),18,5)
    panel("east_wall","x",-.062,(-2.2,2.2),(-.54,.54),18,5)
    panel("north_wall","y",-.062,(-3.1,3.1),(-.54,.54),22,5)
    panel("south_wall","y",.062,(-3.1,3.1),(-.54,.54),22,5)
    panel("nav_obstacle","x",-.182,(-.32,.32),(-.27,.27),8,7)
    panel("nav_obstacle","x",.182,(-.32,.32),(-.27,.27),8,7)
    panel("nav_obstacle","y",-.352,(-.16,.16),(-.27,.27),4,7)
    panel("nav_obstacle","y",.352,(-.16,.16),(-.27,.27),4,7)
    output=Path(output)
    output.parent.mkdir(parents=True,exist_ok=True)
    tree.write(output,encoding="utf-8",xml_declaration=True)
    return count


if __name__=="__main__":
    import argparse
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--seed",type=int,default=37)
    a=p.parse_args()
    print(f"Added {enrich(a.source,a.output,a.seed)} visual landmarks")
