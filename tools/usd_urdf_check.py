#!/usr/bin/env python3
"""Static USD <-> URDF check for robot1 (read-only, no Isaac, no GPU).

Needs OpenUSD Python bindings (`pip install usd-core` or Isaac's python.sh).
Compares, per joint: parent/child body, axis direction (signed, in both body
frames), limits (USD degrees -> rad), joint origin (localPos/localRot).
Also compares fixed frames: mount, TCP (gripper_center), D455 optical frame.
Exit code 0 only if every ASSERT row passes. Nothing is written to the USD.
"""
import argparse
import math
import sys
import xml.etree.ElementTree as ET

from pxr import Gf, Usd, UsdGeom, UsdPhysics

ROBOT = '/World/robot1'
AXES = {'X': Gf.Vec3d(1, 0, 0), 'Y': Gf.Vec3d(0, 1, 0), 'Z': Gf.Vec3d(0, 0, 1)}
JOINTS = ['ur_shoulder_pan_joint', 'ur_shoulder_lift_joint', 'ur_elbow_joint',
          'ur_wrist_1_joint', 'ur_wrist_2_joint', 'ur_wrist_3_joint', 'gripper_finger_joint']
FRAMES = ['mid_mount', 'gripper_center', 'd455_camera_optical_frame']
POS_TOL = 1e-5      # m
ROT_TOL = 1e-4      # rad
LIMIT_TOL = 1e-4    # rad
AXIS_TOL = 1e-5


def floats(text, default='0 0 0'):
    return [float(v) for v in (text or default).split()]


def urdf_transform(joint):
    """Child frame in parent frame, in USD's row-vector convention."""
    origin = joint.find('origin')
    xyz = floats(origin.get('xyz') if origin is not None else None)
    roll, pitch, yaw = floats(origin.get('rpy') if origin is not None else None)
    rotation = (Gf.Rotation(Gf.Vec3d.XAxis(), math.degrees(roll)) *
                Gf.Rotation(Gf.Vec3d.YAxis(), math.degrees(pitch)) *
                Gf.Rotation(Gf.Vec3d.ZAxis(), math.degrees(yaw)))
    return Gf.Matrix4d().SetTransform(rotation, Gf.Vec3d(*xyz))


def quat(value):
    return Gf.Quatd(value.GetReal(), Gf.Vec3d(value.GetImaginary()))


def delta(matrix_a, matrix_b):
    diff = matrix_a * matrix_b.GetInverse()
    return (diff.ExtractTranslation().GetLength(),
            math.radians(abs(diff.ExtractRotation().GetAngle())))


def check(usd_path, urdf_path):
    stage = Usd.Stage.Open(usd_path)
    if not stage or not stage.GetPrimAtPath(ROBOT):
        raise SystemExit(f'cannot open {usd_path} or {ROBOT} missing')
    unit = UsdGeom.GetStageMetersPerUnit(stage)
    prims = {p.GetName(): p for p in Usd.PrimRange(stage.GetPrimAtPath(ROBOT))}
    cache = UsdGeom.XformCache()
    model = ET.parse(urdf_path).getroot()
    urdf_joint = {j.get('name'): j for j in model.findall('joint')}
    rows = []

    def add(item, ok, detail, assertion=True):
        rows.append((item, ok, detail, assertion))

    add('stage units/up-axis', unit == 1.0 and UsdGeom.GetStageUpAxis(stage) == 'Z',
        f'metersPerUnit={unit} upAxis={UsdGeom.GetStageUpAxis(stage)}')

    for name in JOINTS:
        joint, prim = urdf_joint[name], prims.get(name)
        if prim is None or not prim.IsA(UsdPhysics.RevoluteJoint):
            add(f'{name} present', False, 'USD revolute joint missing')
            continue
        parent, child = (joint.find(t).get('link') for t in ('parent', 'child'))
        body = [[str(p).rsplit('/', 1)[-1] for p in prim.GetRelationship(r).GetTargets()]
                for r in ('physics:body0', 'physics:body1')]
        # gripper_finger_joint: USD child is the left outer knuckle (URDF child name)
        add(f'{name} parent/child', body == [[parent], [child]],
            f'urdf={parent}->{child} usd={body[0]}->{body[1]}')
        token = prim.GetAttribute('physics:axis').Get()
        local0 = quat(prim.GetAttribute('physics:localRot0').Get())
        local1 = quat(prim.GetAttribute('physics:localRot1').Get())
        urdf_axis = Gf.Vec3d(*floats(joint.find('axis').get('xyz'))).GetNormalized()
        urdf_origin = urdf_transform(joint)
        # axis in the child frame must equal the URDF axis (signed)
        in_child = local1.Transform(AXES[token])
        err = (in_child - urdf_axis).GetLength()
        add(f'{name} axis (child frame, signed)', err < AXIS_TOL,
            f'token={token} usd={tuple(round(c, 6) for c in in_child)} '
            f'urdf={tuple(round(c, 6) for c in urdf_axis)}')
        # axis in the parent frame must equal R(origin) * urdf axis
        in_parent = local0.Transform(AXES[token])
        expected = urdf_origin.ExtractRotation().TransformDir(urdf_axis)
        err = (in_parent - expected).GetLength()
        add(f'{name} axis (parent frame, signed)', err < AXIS_TOL,
            f'usd={tuple(round(c, 6) for c in in_parent)} '
            f'urdf={tuple(round(c, 6) for c in expected)}')
        # origin
        pos = Gf.Vec3d(*prim.GetAttribute('physics:localPos0').Get()) * unit
        err = (pos - urdf_origin.ExtractTranslation()).GetLength()
        add(f'{name} origin xyz', err < POS_TOL, f'|usd-urdf|={err:.2e} m')
        # limits (USD degrees)
        low, high = (prim.GetAttribute(f'physics:{k}Limit').Get() for k in ('lower', 'upper'))
        lim = joint.find('limit')
        want = [float(lim.get('lower')), float(lim.get('upper'))]
        got = [math.radians(low), math.radians(high)]
        add(f'{name} limits rad', all(abs(g - w) < LIMIT_TOL for g, w in zip(got, want)),
            f'usd=[{got[0]:.5f},{got[1]:.5f}] urdf={want}')
        drive = {k: prim.GetAttribute(f'drive:angular:physics:{k}').Get()
                 for k in ('stiffness', 'damping', 'maxForce', 'type', 'targetPosition')}
        add(f'{name} drive (INFO, not asserted)', True, str(drive), assertion=False)

    for frame in FRAMES:
        joint = next(j for j in model.findall('joint') if j.find('child').get('link') == frame)
        parent = joint.find('parent').get('link')
        if frame not in prims or parent not in prims:
            add(f'frame {frame}', False, f'prim missing (frame/{parent})')
            continue
        usd_rel = (cache.GetLocalToWorldTransform(prims[frame]) *
                   cache.GetLocalToWorldTransform(prims[parent]).GetInverse())
        if unit != 1.0:
            usd_rel.SetTranslateOnly(usd_rel.ExtractTranslation() * unit)
        err_pos, err_rot = delta(usd_rel, urdf_transform(joint))
        add(f'frame {frame} in {parent}', err_pos < POS_TOL and err_rot < ROT_TOL,
            f'pos_err={err_pos:.2e} m rot_err={err_rot:.2e} rad')

    mount = prims.get('mid_mount_joint')
    anchor = Gf.Vec3d(*mount.GetAttribute('physics:localPos0').Get()) * unit
    want = Gf.Vec3d(*floats(urdf_joint['mid_mount_joint'].find('origin').get('xyz')))
    add('mid_mount_joint anchor (arm mount, +X forward)',
        (anchor - want).GetLength() < POS_TOL, f'usd={tuple(anchor)} urdf={tuple(want)}')

    optical, depth = prims.get('d455_camera_optical_frame'), prims.get('Camera_Pseudo_Depth')
    if optical and depth:
        a, b = (cache.GetLocalToWorldTransform(p) for p in (optical, depth))
        position = (a.ExtractTranslation() - b.ExtractTranslation()).GetLength()
        look = lambda m: m.TransformDir(Gf.Vec3d(0, 0, -1))  # USD camera looks along -Z
        # ROS optical looks along +Z of the optical frame
        forward = Gf.Dot(a.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized(), look(b).GetNormalized())
        add('D455 optical frame vs Camera_Pseudo_Depth', position < 1e-3 and forward > 0.99999,
            f'pos_err={position:.2e} m forward_dot={forward:.7f}')
    else:
        add('D455 optical frame vs Camera_Pseudo_Depth', False, 'prim missing')
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('usd')
    parser.add_argument('urdf')
    args = parser.parse_args()
    rows = check(args.usd, args.urdf)
    print(f'USD : {args.usd}\nURDF: {args.urdf}\n')
    failed = 0
    for item, ok, detail, assertion in rows:
        tag = 'INFO' if not assertion else ('PASS' if ok else 'FAIL')
        failed += assertion and not ok
        print(f'[{tag}] {item}: {detail}')
    print(f'\n{"FAILED" if failed else "ALL PASSED"} ({failed} failures)')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
