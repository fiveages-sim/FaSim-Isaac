"""Opt-in ROS observation bridge using the exact SDG camera and articulation specs.

No control publishers. Images are RGB8, unresized; joint positions come from the
same PhysX articulation API as capture (including passive and chassis DOFs).
Header stamps identify a sampled bundle. The timing topic separately reports
render-product simulation timestamps and the measured joint sampling time.
"""
import math
import json
import numpy as np

_BRIDGE = None
_CACHE = {}


def status():
    return {'active': _BRIDGE is not None, **(_BRIDGE.info() if _BRIDGE else {})}


def stop():
    global _BRIDGE
    if _BRIDGE is not None:
        bridge, _BRIDGE = _BRIDGE, None
        bridge.close()
    return {'ok': True, 'active': False}


def start(robot_key, task_key, namespace='/sdg/inference', hz=20.):
    global _BRIDGE
    if _BRIDGE is not None:
        raise RuntimeError('Observation bridge already active; stop it first')
    if not math.isfinite(hz) or not 0 < hz <= 60:
        raise ValueError('Observation hz must be in (0,60]')
    bridge = Bridge(robot_key, task_key, namespace, hz)
    _BRIDGE = bridge
    return {'ok': True, **status()}


class Bridge:
    def __init__(self, robot_key, task_key, namespace, hz):
        import omni.usd
        import omni.timeline
        import omni.kit.app
        import omni.replicator.core as rep
        import rclpy
        from sensor_msgs.msg import Image, JointState
        from std_msgs.msg import String
        from rclpy.qos import qos_profile_sensor_data
        from isaacsim.core.experimental.prims import Articulation
        from .config_io import load_robot_config, load_task_config
        self.node = None
        self.cameras = []
        self.subscription = None
        self.error = None
        self.samples = 0
        self.last = None
        self.robot_key, self.task_key = robot_key, task_key
        self.timeline = omni.timeline.get_timeline_interface()
        if not self.timeline.is_playing():
            raise RuntimeError('Play the PhysX scene before starting observations')
        from isaacsim.core.simulation_manager import SimulationManager
        if SimulationManager.get_active_physics_engine() != 'physx':
            raise RuntimeError('SDG inference observations require actual PhysX')
        self.context = omni.usd.get_context()
        self.stage_id = self.context.get_stage_id()
        robot, task = load_robot_config(robot_key), load_task_config(robot_key, task_key)
        self.namespace = '/' + namespace.strip('/')
        self.period = 1./hz
        self.Image, self.JointState = Image, JointState
        self.String = String
        try:
            self.art = Articulation(robot.articulation_prim)
            self.names = list(self.art.dof_names)
            if not self.names or (robot.expected_dof_count and len(self.names) != robot.expected_dof_count):
                raise RuntimeError('Articulation DOF count differs from SDG configuration')
            if not rclpy.ok():
                rclpy.init()
            self.node = rclpy.create_node('sdg_inference_observations')
            self.joint_topic = self.namespace+'/joint_states'
            self.joint_pub = self.node.create_publisher(JointState, self.joint_topic, qos_profile_sensor_data)
            self.timing_pub = self.node.create_publisher(String, self.namespace+'/timing', qos_profile_sensor_data)
            for spec in task.cameras:
                prim = self.context.get_stage().GetPrimAtPath(spec.prim_path)
                if not prim or prim.GetTypeName() != 'Camera':
                    raise RuntimeError('Missing SDG camera '+spec.prim_path)
                key = (self.stage_id, spec.prim_path, tuple(spec.resolution))
                if key not in _CACHE:
                    rp = rep.create.render_product(spec.prim_path, spec.resolution)
                    rgb = rep.annotators.get('rgb')
                    render_time = rep.AnnotatorRegistry.get_annotator('IsaacReadSimulationTime')
                    render_time.initialize(resetOnStop=True)
                    _CACHE[key] = (rp, rgb, render_time)
                rp, rgb, render_time = _CACHE[key]
                rgb.attach(rp)
                render_time.attach(rp)
                topic = self.namespace+'/'+spec.name+'/rgb'
                pub = self.node.create_publisher(Image, topic, qos_profile_sensor_data)
                self.cameras.append({'spec':spec,'rp':rp,'rgb':rgb,'render_time':render_time,'pub':pub,'topic':topic})
            if not self.cameras:
                raise RuntimeError('No SDG cameras configured')
            self.subscription = omni.kit.app.get_app().get_post_update_event_stream().create_subscription_to_pop(self.update, name='sdg.inference.observations')
        except Exception:
            self.close()
            raise

    def update(self, event):
        if self.error or not self.timeline.is_playing():
            return
        try:
            if self.context.get_stage_id() != self.stage_id:
                raise RuntimeError('Stage replaced; stop and restart observation bridge')
            now = self.timeline.get_current_time()
            if self.last is not None:
                if now < self.last:
                    raise RuntimeError('Simulation time reset; restart observation bridge')
                if now-self.last < self.period-1e-8:
                    return
            images = []
            source_stamps = {'observation.state': now}
            for camera in self.cameras:
                time_data = camera['render_time'].get_data()
                if not time_data or 'simulationTime' not in time_data:
                    return
                rendered_at = float(time_data['simulationTime'])
                if not math.isfinite(rendered_at) or rendered_at <= 0:
                    return
                if rendered_at > now+1e-6:
                    raise RuntimeError('Render timestamp ahead of simulation clock')
                a = np.asarray(camera['rgb'].get_data())
                w,h = camera['spec'].resolution
                if a.shape not in [(h,w,4),(h,w,3)] or a.dtype != np.uint8:
                    return  # render warm-up: do not stamp/publish empty frames
                images.append(np.ascontiguousarray(a[:,:,:3]))
                source_stamps['observation.images.'+camera['spec'].name] = rendered_at
            q = self.art.get_dof_positions()
            q = np.asarray(q.numpy() if hasattr(q,'numpy') else q).reshape(-1)
            if len(q) != len(self.names) or not np.isfinite(q).all():
                raise RuntimeError('Invalid measured articulation state')
            stamp_sec = int(now)
            stamp_ns = int((now-stamp_sec)*1e9)
            msg = self.JointState()
            msg.header.stamp.sec, msg.header.stamp.nanosec = stamp_sec, stamp_ns
            msg.header.frame_id = 'sdg_articulation'
            msg.name, msg.position = self.names, q.astype(float).tolist()
            self.joint_pub.publish(msg)
            for camera, a in zip(self.cameras, images):
                m = self.Image()
                m.header.stamp = msg.header.stamp
                m.header.frame_id = camera['spec'].name
                m.height,m.width = a.shape[:2]
                m.encoding,m.is_bigendian,m.step = 'rgb8',0,m.width*3
                m.data = a.tobytes()
                camera['pub'].publish(m)
            timing = self.String()
            timing.data = json.dumps({'schema_version':1,'sample_ns':stamp_sec*1_000_000_000+stamp_ns,
                                     'sampled_at':now,'source_stamps':source_stamps,
                                     'timestamp_basis':'render_product_simulation_time',
                                     'sample_sequence':self.samples})
            self.timing_pub.publish(timing)
            self.last = now
            self.samples += 1
        except Exception as exc:
            self.error = str(exc)
            print('[sdg] inference observation bridge stopped publishing: '+self.error, flush=True)

    def info(self):
        return {'robot_key':self.robot_key,'task_key':self.task_key,'samples':self.samples,
                'last_sim_time':self.last,'error':self.error,'joint_names':self.names,
                'joint_topic':self.joint_topic,'hz':1/self.period,
                'timestamp_basis':'bundle headers: buffer read; timing topic: render-product simulationTime and state sample',
                'timing_topic':self.namespace+'/timing',
                'cameras':[{'name':c['spec'].name,'prim':c['spec'].prim_path,'resolution':list(c['spec'].resolution),'topic':c['topic']} for c in self.cameras]}

    def close(self):
        self.subscription = None
        for c in self.cameras:
            c['rgb'].detach(c['rp'])
            c['render_time'].detach(c['rp'])
        self.cameras.clear()
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
