#!/usr/bin/env python3
"""Convert CARLA OpenDRIVE driving lanes into a simple static Gazebo mesh."""
from __future__ import annotations
import argparse, math, xml.etree.ElementTree as ET
from pathlib import Path
DRIVING_TYPES = {"driving", "entry", "exit", "onRamp", "offRamp", "connectingRamp", "slipLane"}
def profile_value(entries, station, station_key):
    if not entries: return 0.0
    selected = entries[0]
    for entry in entries:
        if float(entry.get(station_key, "0")) <= station + 1e-9: selected = entry
        else: break
    ds = station - float(selected.get(station_key, "0"))
    a,b,c,d = (float(selected.get(k, "0")) for k in ("a","b","c","d"))
    return a+b*ds+c*ds*ds+d*ds*ds*ds
def lane_width(lane, section_s, station):
    entries = lane.findall("width")
    return max(0.0, profile_value(entries, station-section_s, "sOffset")) if entries else 0.0
def road_pose(geometry, station, elevations):
    s0=float(geometry.get("s")); x0=float(geometry.get("x")); y0=float(geometry.get("y"))
    h0=float(geometry.get("hdg")); ds=station-s0
    if geometry.find("line") is not None:
        x=x0+ds*math.cos(h0); y=y0+ds*math.sin(h0); h=h0
    elif (arc:=geometry.find("arc")) is not None:
        k=float(arc.get("curvature","0"))
        if abs(k)<1e-12: x=x0+ds*math.cos(h0); y=y0+ds*math.sin(h0); h=h0
        else:
            h=h0+k*ds; x=x0+(math.sin(h)-math.sin(h0))/k; y=y0-(math.cos(h)-math.cos(h0))/k
    else: return None
    return x,y,profile_value(elevations,station,"s"),h
def lateral_xy(x,y,h,t): return x-math.sin(h)*t, y+math.cos(h)*t
def sample_stations(start,end,step):
    n=max(1,math.ceil((end-start)/step))
    return [start+(end-start)*i/n for i in range(n+1)]
def convert(xodr_path,out_dir,step):
    root=ET.parse(xodr_path).getroot(); vertices=[]; faces=[]; skipped=0
    for road in root.findall("road"):
        road_length=float(road.get("length","0"))
        geometries=road.findall("./planView/geometry")
        sections=road.findall("./lanes/laneSection")
        offsets=road.findall("./lanes/laneOffset")
        elevations=road.findall("./elevationProfile/elevation")
        for si,section in enumerate(sections):
            ss=float(section.get("s"))
            se=float(sections[si+1].get("s")) if si+1<len(sections) else road_length
            sides=[]
            for side in ("left","right"):
                lanes=[l for l in section.findall(f"./{side}/lane")
                       if int(l.get("id","0"))!=0 and l.get("type") in DRIVING_TYPES]
                sides.append(sorted(lanes,key=lambda l:abs(int(l.get("id","0")))))
            for geom in geometries:
                gs=float(geom.get("s")); ge=gs+float(geom.get("length"))
                start=max(ss,gs); end=min(se,ge)
                if end-start<1e-5: continue
                if geom.find("line") is None and geom.find("arc") is None:
                    skipped+=1; continue
                stations=sample_stations(start,end,step)
                for lanes in sides:
                    for idx,lane in enumerate(lanes):
                        lane_id=int(lane.get("id")); rows=[]
                        for station in stations:
                            pose=road_pose(geom,station,elevations)
                            if pose is None: continue
                            x,y,z,h=pose; offset=profile_value(offsets,station,"s")
                            widths=[lane_width(item,ss,station) for item in lanes]
                            inner_distance=sum(widths[:idx]); width=widths[idx]
                            if width<=1e-4: continue
                            if lane_id>0: ti,to=offset+inner_distance,offset+inner_distance+width
                            else: ti,to=offset-inner_distance,offset-inner_distance-width
                            ix,iy=lateral_xy(x,y,h,ti); ox,oy=lateral_xy(x,y,h,to)
                            rows.append(((ix,iy,z),(ox,oy,z)))
                        if len(rows)<2: continue
                        base=len(vertices)+1
                        for inner,outer in rows: vertices.extend((inner,outer))
                        for i in range(len(rows)-1):
                            a=base+2*i; b=a+1; c=a+2; d=a+3
                            faces.extend(((a,c,d),(a,d,b)) if lane_id>0 else ((a,d,c),(a,c,b)))
    if not vertices or not faces: raise RuntimeError("No supported drivable lane geometry found.")
    min_x=min(v[0] for v in vertices); max_x=max(v[0] for v in vertices)
    min_y=min(v[1] for v in vertices); max_y=max(v[1] for v in vertices); min_z=min(v[2] for v in vertices)
    ox=(min_x+max_x)/2; oy=(min_y+max_y)/2
    shifted=[(x-ox,y-oy,z-min_z+0.03) for x,y,z in vertices]
    model_dir=out_dir/"models"/"carla_town10_road_network"
    mesh_dir=model_dir/"meshes"; mesh_dir.mkdir(parents=True,exist_ok=True)
    obj=mesh_dir/"Town10HD_Opt_roads.obj"
    lines=["mtllib Town10HD_Opt_roads.mtl","o carla_town10_drivable_lanes","usemtl asphalt"]
    lines.extend(f"v {x:.4f} {y:.4f} {z:.4f}" for x,y,z in shifted)
    normal_sums=[[0.0,0.0,0.0] for _ in shifted]
    for face in faces:
        p0,p1,p2=(shifted[index-1] for index in face)
        u=(p1[0]-p0[0],p1[1]-p0[1],p1[2]-p0[2])
        v=(p2[0]-p0[0],p2[1]-p0[1],p2[2]-p0[2])
        n=(u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0])
        for index in face:
            for axis in range(3): normal_sums[index-1][axis]+=n[axis]
    normals=[]
    for normal in normal_sums:
        length=math.sqrt(sum(component*component for component in normal))
        normals.append(tuple(component/length for component in normal) if length>1e-12 else (0.0,0.0,1.0))
    lines.extend(f"vn {x:.6f} {y:.6f} {z:.6f}" for x,y,z in normals)
    lines.extend("f "+" ".join(f"{index}//{index}" for index in face) for face in faces)
    obj.write_text("\n".join(lines)+"\n",encoding="utf-8")
    (mesh_dir/"Town10HD_Opt_roads.mtl").write_text(
        "newmtl asphalt\nKa 0.22 0.22 0.22\nKd 0.30 0.30 0.30\nKs 0.05 0.05 0.05\nNs 8\n",encoding="ascii")
    (model_dir/"model.config").write_text(
        '<?xml version="1.0"?>\n<model><name>CARLA Town10HD OpenDRIVE road network</name><version>1.0</version><sdf version="1.6">model.sdf</sdf><description>Static drivable-lane mesh generated from CARLA Town10HD_Opt OpenDRIVE.</description></model>\n',encoding="utf-8")
    (model_dir/"model.sdf").write_text('''<?xml version="1.0"?>
<sdf version="1.6"><model name="carla_town10_road_network"><static>true</static><link name="roads">
<collision name="road_collision"><geometry><mesh><uri>meshes/Town10HD_Opt_roads.obj</uri></mesh></geometry></collision>
<visual name="road_visual"><geometry><mesh><uri>meshes/Town10HD_Opt_roads.obj</uri></mesh></geometry>
<material><ambient>0.24 0.24 0.24 1</ambient><diffuse>0.30 0.30 0.30 1</diffuse></material></visual>
</link></model></sdf>
''',encoding="utf-8")
    world_dir=out_dir/"worlds"; world_dir.mkdir(parents=True,exist_ok=True)
    (world_dir/"carla_town10_road_network.sdf").write_text("""<?xml version="1.0"?>
<sdf version="1.6">
  <world name="carla_town10_road_network">
    <light name="sun" type="directional">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 100 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="ground">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>10000 10000</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>10000 10000</size></plane></geometry>
          <material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.35 0.35 0.35 1</diffuse></material>
        </visual>
      </link>
    </model>
    <include><uri>model://carla_town10_road_network</uri></include>
  </world>
</sdf>
""", encoding="utf-8")
    print(f"Road mesh: {obj}")
    print(f"Gazebo world: {world_dir/'carla_town10_road_network.sdf'}")
    print(f"Vertices: {len(shifted):,}; triangles: {len(faces):,}; unsupported geometry segments skipped: {skipped}")
def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--xodr",required=True,type=Path); p.add_argument("--out",required=True,type=Path)
    p.add_argument("--step",type=float,default=1.0)
    a=p.parse_args()
    if a.step<=0: p.error("--step must be greater than zero")
    convert(a.xodr,a.out,a.step)
if __name__=="__main__": main()

