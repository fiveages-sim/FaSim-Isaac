"""Isaac adapter for opt-in layout v2. Never turns an Xform into a rigid body."""
from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

from .randomization_v2 import _hash, pose

_ACTIVE = False

def is_active():
    return _ACTIVE


def _rotation_matrix(matrix):
    # Polar decomposition: ExtractRotationQuat does not remove nonuniform scale.
    u, singular, vt = np.linalg.svd(np.array(matrix)[:3, :3])
    rotation = u @ vt
    if min(singular) < 1e-9 or np.linalg.det(rotation) < 0:
        raise ValueError('Singular/reflected Xforms are unsupported')
    return rotation


def read_xform_world(stage, path):
    from pxr import Gf, UsdGeom
    m = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(0)
    rotation = Gf.Matrix3d(*_rotation_matrix(m).reshape(-1).tolist())
    q = rotation.ExtractRotation().GetQuat()
    return {'pos': list(m.ExtractTranslation()), 'quat': [q.GetReal(), *q.GetImaginary()]}


def write_xform_world(stage, path, rec):
    """Session-only world transform; preserve linear stretch and rotated parents."""
    from pxr import Gf, Usd, UsdGeom
    p,q=pose(rec);prim=stage.GetPrimAtPath(path);xf=UsdGeom.Xformable(prim)
    old=xf.ComputeLocalToWorldTransform(0)
    old_rotation=_rotation_matrix(old)
    new_rotation=Gf.Matrix3d(Gf.Rotation(Gf.Quatd(float(q[0]),Gf.Vec3d(*q[1:]))))
    linear=np.array(old)[:3,:3] @ np.array(old_rotation).T @ np.array(new_rotation)
    world=np.eye(4);world[:3,:3]=linear;world[3,:3]=p
    world=Gf.Matrix4d(*world.reshape(-1).tolist())
    reset=xf.GetResetXformStack()
    parent=UsdGeom.XformCache().GetLocalToWorldTransform(prim.GetParent())
    local=world if reset else world*parent.GetInverse()
    with Usd.EditContext(stage,stage.GetSessionLayer()):
        attr=prim.GetAttribute('xformOp:transform:sdgLayout')
        op=UsdGeom.XformOp(attr) if attr else xf.AddTransformOp(opSuffix='sdgLayout')
        op.Set(local);xf.SetXformOpOrder([op],resetXformStack=reset)


class IsaacLayoutBackend:
    def __init__(self):
        import omni.usd
        import omni.timeline
        self.stage=omni.usd.get_context().get_stage()
        if self.stage is None:raise RuntimeError('No open stage')
        from pxr import UsdGeom
        if not np.isclose(UsdGeom.GetStageMetersPerUnit(self.stage), 1.0):
            raise ValueError('v2 requires a metre-based stage (metersPerUnit = 1)')
        self.timeline=omni.timeline.get_timeline_interface()
        self.views={};self.was_playing=False

    def paths(self,root):
        from pxr import Usd
        p=self.stage.GetPrimAtPath(root)
        if not p:raise ValueError(f'Selector root does not exist: {root}')
        return [str(p.GetPath()) for p in Usd.PrimRange(p)]

    def describe(self,path,kind='auto'):
        from pxr import Usd,UsdGeom,UsdPhysics
        p=self.stage.GetPrimAtPath(path)
        if not p or not p.IsActive() or not UsdGeom.Xformable(p) or p.IsInstanceProxy():
            raise ValueError(f'{path}: not an editable active Xform')
        cur=p
        while cur and not cur.IsPseudoRoot():
            if cur.HasAPI(UsdPhysics.ArticulationRootAPI):raise ValueError(f'{path}: articulation randomization unsupported')
            if cur!=p and cur.HasAPI(UsdPhysics.RigidBodyAPI):raise ValueError(f'{path}: descendant of a rigid body unsupported')
            cur=cur.GetParent()
        rigid=p.HasAPI(UsdPhysics.RigidBodyAPI)
        if kind=='frame':
            if rigid:raise ValueError('Region frame must be static, not a rigid body')
            return 'frame'
        if kind!='auto' and (kind=='rigid_body')!=rigid:raise ValueError(f'{path}: configured kind disagrees with USD')
        if not rigid:
            for child in Usd.PrimRange(p):
                if child!=p and (child.HasAPI(UsdPhysics.RigidBodyAPI) or child.HasAPI(UsdPhysics.ArticulationRootAPI)):
                    raise ValueError(f'{path}: Xform groups containing physics bodies unsupported')
            return 'xform'
        # All robot links connected to a joint are intentionally outside v2 scope.
        for joint in self.stage.Traverse():
            if joint.IsA(UsdPhysics.Joint):
                j=UsdPhysics.Joint(joint)
                if p.GetPath() in j.GetBody0Rel().GetTargets()+j.GetBody1Rel().GetTargets():
                    raise ValueError(f'{path}: constrained/jointed rigid body unsupported')
        return 'rigid_body'

    def _view(self,path):
        if path not in self.views:
            from pxr import PhysxSchema
            from isaacsim.core.experimental.prims import RigidPrim
            prim=self.stage.GetPrimAtPath(path)
            if not prim.HasAPI(PhysxSchema.PhysxRigidBodyAPI):
                raise ValueError(f'{path}: author PhysxRigidBodyAPI before Play; runtime schema mutation is unsafe')
            self.views[path]=RigidPrim(paths=path,reset_xform_op_properties=False)
        v=self.views[path]
        if not v.is_physics_tensor_entity_valid():raise RuntimeError(f'{path}: invalid physics view; no USD pose fallback')
        return v

    def read(self,path,kind):
        if kind!='rigid_body':return read_xform_world(self.stage,path)
        v=self._view(path);p,q=v.get_world_poses();lin,ang=v.get_velocities()
        return {'pos':p.numpy().reshape(-1).tolist(),'quat':q.numpy().reshape(-1).tolist(),
                'velocity':np.r_[lin.numpy().reshape(-1),ang.numpy().reshape(-1)].tolist()}

    def write(self,path,kind,rec):
        if kind!='rigid_body':write_xform_world(self.stage,path,rec);return
        v=self._view(path);p,q=pose(rec);v.set_world_poses(positions=[p.tolist()],orientations=[q.tolist()])
        velocity=np.array(rec.get('velocity',[0.]*6),dtype=float).reshape(6)
        v.set_velocities(linear_velocities=[velocity[:3].tolist()],angular_velocities=[velocity[3:].tolist()])

    def scene_signature(self):
        # Bind baselines to the stage and referenced local layer revisions, not live session edits.
        files=[]
        for layer in self.stage.GetUsedLayers():
            p=Path(layer.realPath) if layer.realPath else None
            if p and p.is_file():
                st=p.stat();files.append([str(p.resolve()),st.st_size,st.st_mtime_ns])
        root=self.stage.GetRootLayer()
        return _hash({'root':root.identifier,'layers':sorted(files)})

    def begin(self):
        global _ACTIVE
        if _ACTIVE:raise RuntimeError('Another layout operation is active')
        from .motion_launch import is_running
        if is_running():raise RuntimeError('Stop motion-generation before changing a layout')
        lc=sys.modules.get('live_capture')
        if lc and getattr(lc,'_S',{}).get('armed'):raise RuntimeError('Stop capture before changing a layout')
        lr=sys.modules.get('fasim.replicator.sdg.live_replay')
        if lr and lr.status().get('playing'):raise RuntimeError('Stop replay before changing a layout')
        if self.timeline.is_stopped():raise RuntimeError('Play the scene and keep the robot in HOLD before randomization')
        self.was_playing=self.timeline.is_playing();self.timeline.pause()
        _ACTIVE = True

    def settle(self,steps,settle_fn):
        if steps:
            if settle_fn is None:raise RuntimeError('A physics settle callback is required')
            self.timeline.play()
            try:settle_fn(steps)
            finally:self.timeline.pause()

    def end(self):
        global _ACTIVE
        try:
            if self.was_playing:self.timeline.play()
            else:self.timeline.pause()
        finally:
            _ACTIVE = False
