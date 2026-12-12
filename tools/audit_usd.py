"""Read-only OpenUSD asset and robot1 URDF comparison for the CPU handoff."""
import argparse
import json
import math
import xml.etree.ElementTree as ET

from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdUtils


def urdf_origin(joint):
    origin = joint.find('origin')
    return {name: [float(value) for value in origin.get(name, '0 0 0').split()]
            if origin is not None else [0.0] * 3 for name in ('xyz', 'rpy')}


def inspect(usd, urdf):
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(Sdf.AssetPath(usd))
    stage = Usd.Stage.Open(usd)
    if not stage:
        raise RuntimeError(f'Cannot open {usd}')
    robot = stage.GetPrimAtPath('/World/robot1')
    if not robot:
        raise RuntimeError('Missing /World/robot1')
    unit = UsdGeom.GetStageMetersPerUnit(stage)
    prims = {prim.GetName(): prim for prim in Usd.PrimRange(robot)}
    cache = UsdGeom.XformCache()
    model = ET.parse(urdf)
    arm = [j for j in model.findall('joint') if j.get('name').startswith('ur_')
           and j.get('type') in ('revolute', 'continuous')]

    def attr(prim, key):
        value = prim.GetAttribute(key)
        return value.Get() if value else None

    def relative(child, parent):
        if child not in prims or parent not in prims:
            return None
        matrix = (cache.GetLocalToWorldTransform(prims[child]) *
                  cache.GetLocalToWorldTransform(prims[parent]).GetInverse())
        return {'xyz_m': list(matrix.ExtractTranslation() * unit),
                'rotation_matrix': [list(row) for row in matrix.ExtractRotationMatrix()]}

    joints = []
    for joint in arm:
        name = joint.get('name')
        prim = prims.get(name)
        axis = [float(value) for value in joint.find('axis').get('xyz').split()]
        limit = joint.find('limit')
        row = {'name': name, 'usd_present': bool(prim and prim.IsA(UsdPhysics.RevoluteJoint)),
               'urdf_axis_in_child': axis,
               'urdf_limits_rad': [float(limit.get(key)) for key in ('lower', 'upper')]}
        if row['usd_present']:
            token = attr(prim, 'physics:axis')
            local_rotation = attr(prim, 'physics:localRot1')
            bounds = [attr(prim, f'physics:{key}Limit') for key in ('lower', 'upper')]
            body1 = [str(path) for path in prim.GetRelationship('physics:body1').GetTargets()]
            row['usd_body1'] = body1
            row['usd_axis_token'] = token
            basis = {'X': Gf.Vec3d(1, 0, 0), 'Y': Gf.Vec3d(0, 1, 0), 'Z': Gf.Vec3d(0, 0, 1)}
            if local_rotation is not None and token in basis:
                rotation = Gf.Quatd(local_rotation.GetReal(), Gf.Vec3d(local_rotation.GetImaginary()))
                child_axis = rotation.Transform(basis[token])
                row['usd_axis_in_body1'] = list(child_axis)
                if len(body1) == 1 and body1[0].rsplit('/', 1)[-1] == joint.find('child').get('link'):
                    row['axis_dot_in_matched_child'] = Gf.Dot(child_axis, Gf.Vec3d(*axis))
            row['usd_limits_rad'] = [math.radians(bound) if bound is not None and math.isfinite(bound)
                                     else None for bound in bounds]
            if all(bound is not None for bound in row['usd_limits_rad']):
                row['limit_delta_rad'] = [usd_bound - urdf_bound for usd_bound, urdf_bound
                                          in zip(row['usd_limits_rad'], row['urdf_limits_rad'])]
        joints.append(row)

    frames = {}
    for frame in ('mid_mount', 'gripper_center', 'd455_camera_optical_frame'):
        joint = next(j for j in model.findall('joint') if j.find('child').get('link') == frame)
        parent = joint.find('parent').get('link')
        frames[frame] = {'urdf_parent': parent, 'urdf_origin': urdf_origin(joint),
                         'usd_relative_to_urdf_parent': relative(frame, parent),
                         'usd_relative_to_chassis': relative(frame, 'chassis_link')}
    mount = prims.get('mid_mount_joint')
    anchor = attr(mount, 'physics:localPos0') if mount else None
    frames['mid_mount']['usd_anchor0_m'] = list(anchor * unit) if anchor is not None else None

    gripper = {}
    for prim in Usd.PrimRange(robot):
        if prim.IsA(UsdPhysics.Joint) and prim.GetName().startswith('gripper_'):
            gripper[prim.GetName()] = {
                'schemas': prim.GetAppliedSchemas(),
                'attributes': {a.GetName(): repr(a.Get()) for a in prim.GetAttributes()
                               if a.GetName().startswith(('drive:', 'physxMimicJoint:'))},
                'mimic_targets': {r.GetName(): [str(path) for path in r.GetTargets()]
                                  for r in prim.GetRelationships()
                                  if r.GetName().startswith('physxMimicJoint:')},
            }
    return {'usd': usd, 'urdf': urdf, 'meters_per_unit': unit, 'frames': frames,
            'arm': joints, 'gripper': gripper,
            'resolved_layers': [layer.identifier for layer in layers],
            'resolved_assets': [str(asset) for asset in assets],
            'unresolved_assets': [str(asset) for asset in unresolved]}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('usd')
    parser.add_argument('urdf')
    arguments = parser.parse_args()
    print(json.dumps(inspect(arguments.usd, arguments.urdf), indent=2, allow_nan=False))
