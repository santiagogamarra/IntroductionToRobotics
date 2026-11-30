#!/usr/bin/env python3
"""Check the selected Chapter 03 endpoints against the three-solid GroupB2 STEP.

Requires NumPy and CadQuery (including OCP), and the companion IK script.
Usage:
    python 03_Cup_Holder_CAD_Endpoint_Check.py
    python 03_Cup_Holder_CAD_Endpoint_Check.py --step model.STEP --output-json checks.json

Checks endpoints only. The base body, physical cup, fasteners and obstacles
are not part of the supplied three-solid STEP. Table level is the plane z=0.
"""
import argparse
import importlib.util
import json
import math
from pathlib import Path

import cadquery as cq
import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

DEFAULT_STEP = Path(__file__).resolve().with_name('Cup_Holder_Arm_GroupB2.STEP')

_solver_path=Path(__file__).with_name('03_Inverse_Kinematics_Cup_Holder.py')
_spec=importlib.util.spec_from_file_location('cup_holder_ik',_solver_path)
ik=importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ik)


def vector(value):
    return np.array(value.toTuple())


def bore_centres(solid):
    centres=[]
    for face in solid.Faces():
        if face.geomType()!='CYLINDER':
            continue
        cyl=BRepAdaptor_Surface(face.wrapped).Cylinder()
        if abs(cyl.Radius()-5.0)>1e-7:
            continue
        origin=np.array(cyl.Location().Coord())
        axis=np.array(cyl.Axis().Direction().Coord())
        # Project onto the bore axis to handle split cylindrical faces.
        point=origin+np.dot(vector(face.Center())-origin,axis)*axis
        if not any(np.linalg.norm(point-old)<1e-5 for old in centres):
            centres.append(point)
    return centres


def support_floor(solid):
    for face in solid.Faces():
        edges=face.Edges()
        if (face.geomType()=='PLANE' and edges and
            all(edge.geomType()=='CIRCLE' and abs(edge.radius()-39)<1e-7
                for edge in edges)):
            return face
    raise ValueError('The circular 78 mm cup-support floor was not found.')


def load_cad(step_path):
    solids=cq.importers.importStep(str(step_path)).solids().vals()
    if len(solids)!=3:
        raise ValueError('Expected three solids in the GroupB2 STEP.')
    # GroupB2 export order: upper arm, forked forearm, cup holder.
    upper,forearm,holder=solids
    holes=bore_centres(upper)
    if len(holes)!=2:
        raise ValueError('Expected the upper-arm shoulder and elbow bores.')
    shoulder=min(holes,key=lambda p:p[1])
    elbow=max(holes,key=lambda p:p[1])
    wrist=bore_centres(holder)[0]
    q3=math.atan2(wrist[2]-elbow[2],wrist[1]-elbow[1])
    normal=vector(support_floor(holder).normalAt())
    beta=math.atan2(-normal[1],normal[2])
    q4=beta-q3
    axis=np.array([1.,0.,0.])
    # Remove the small exported elbow/wrist rotations before articulation.
    forearm=forearm.rotate(tuple(elbow),tuple(elbow+axis),-math.degrees(q3))
    holder=holder.rotate(tuple(elbow),tuple(elbow+axis),-math.degrees(q3))
    wrist_zero=bore_centres(holder)[0]
    holder=holder.rotate(tuple(wrist_zero),tuple(wrist_zero+axis),-math.degrees(q4))
    return {'upper':upper,'forearm':forearm,'holder':holder,
            'shoulder':shoulder,'elbow':elbow,'wrist':wrist_zero,'axis':axis,
            'export_angles_deg':{'q3':math.degrees(q3),'q4':math.degrees(q4),
                                 'beta':math.degrees(beta)}}


def articulate(model,q_deg):
    q1,q2,q3,q4=map(float,q_deg)
    shoulder,elbow,wrist,axis=(model[k] for k in ['shoulder','elbow','wrist','axis'])
    upper=model['upper'].rotate(tuple(shoulder),tuple(shoulder+axis),q2)
    forearm=model['forearm'].rotate(tuple(elbow),tuple(elbow+axis),q3).rotate(
        tuple(shoulder),tuple(shoulder+axis),q2)
    holder=model['holder'].rotate(tuple(wrist),tuple(wrist+axis),q4).rotate(
        tuple(elbow),tuple(elbow+axis),q3).rotate(
        tuple(shoulder),tuple(shoulder+axis),q2)
    # CAD +Y maps to model +X and CAD +X maps to model -Y.
    # The model shoulder is 120 mm above table level.
    return [solid.translate(tuple(-shoulder)).rotate((0,0,0),(0,0,1),q1-90).translate(
        (0,0,ik.H*1000)) for solid in [upper,forearm,holder]]


def overlap_volume(first,second):
    operation=BRepAlgoAPI_Common(first.wrapped,second.wrapped)
    operation.Build()
    if not operation.IsDone():
        raise RuntimeError('CAD Boolean intersection failed.')
    properties=GProp_GProps()
    BRepGProp.VolumeProperties_s(operation.Shape(),properties)
    return abs(float(properties.Mass()))


def check_endpoints(step_path):
    model=load_cad(step_path)
    transfer=ik.solve_adopted_transfer()
    result={'source_step':Path(step_path).name,
            'scope':'Endpoint checks of the three supplied solids and table plane z=0',
            'export_angles_deg':model['export_angles_deg'],
            'transfer':transfer,'cad_checks':{}}
    for name,endpoint in transfer['endpoints'].items():
        solids=articulate(model,endpoint['selected']['q_deg'])
        tcp=vector(support_floor(solids[2]).Center())
        normal=vector(support_floor(solids[2]).normalAt())
        pairs=[(0,1,'upper-forearm'),(0,2,'upper-holder'),(1,2,'forearm-holder')]
        overlap={label:overlap_volume(solids[i],solids[j]) for i,j,label in pairs}
        distance={label:solids[i].distance(solids[j]) for i,j,label in pairs}
        check={'tcp_mm':tcp.tolist(),
               'tcp_error_mm':float(np.linalg.norm(tcp-np.array(endpoint['target_m'])*1000)),
               'cup_axis_vector_error':float(np.linalg.norm(normal-[0,0,1])),
               'overlap_volume_mm3':overlap,'pair_distances_mm':distance,
               'lowest_solid_z_mm':min(s.BoundingBox().zmin for s in solids)}
        check['passed']=(max(overlap.values())<1e-6 and check['lowest_solid_z_mm']>0
                         and check['tcp_error_mm']<1e-6
                         and check['cup_axis_vector_error']<1e-10)
        if not check['passed']:
            raise AssertionError({name:check})
        result['cad_checks'][name]=check
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--step', type=Path, default=DEFAULT_STEP,
                        help='STEP file to check (default: bundled Group B2 model)')
    parser.add_argument('--output-json',type=Path)
    args=parser.parse_args()
    result=check_endpoints(args.step)
    print(json.dumps(result,indent=2))
    if args.output_json:
        args.output_json.write_text(json.dumps(result,indent=2),encoding='utf-8')


if __name__=='__main__':
    main()
