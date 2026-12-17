"""Nonblocking ROS preparation and continuous EE targets for the Isaac update loop."""
import time
import threading
from fnmatch import fnmatchcase
import numpy as np
from .replay_profile import ros_name


class ReplayROS:
    def __init__(self, plan, episode):
        import rclpy
        from rclpy.parameter import Parameter
        from controller_manager_msgs.srv import ListControllers, SwitchController
        self.rclpy = rclpy
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node('sdg_live_replay', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.plan, self.episode = plan, episode
        self.p = plan['contract']['profile']
        self.name = lambda s: ros_name(self.p['namespace'], s)
        self.paused_controllers = []
        self.phase = 'controllers'
        self.future = None
        self.ready = False
        self.wait_reason = 'controller services'
        self.joint_samples = 0
        self.joint_wall = 0.
        self.joint_ranges = {}
        self.feedback = {}
        self.fsm = None
        self.fsm_serial = 0
        self.sent_grips = {}
        self.sent = {}
        self.sent_wall = None
        self.restoring = False
        try:
            self.cm = self.p['controllers']
            self.cm_names = list(self.cm.get('ee_required' if plan['drive']=='ee' else 'joint_pause', []))
            manager = self.name(self.cm.get('manager', 'controller_manager')).rstrip('/')
            self.list_client = self.node.create_client(ListControllers, manager+'/list_controllers') if self.cm_names else None
            self.switch_client = self.node.create_client(SwitchController, manager+'/switch_controller') if self.cm_names else None
            if plan['drive'] == 'ee':
                self._init_ee()
            self._start_executor()
        except Exception:
            self.close()
            raise

    def _init_ee(self):
        from geometry_msgs.msg import Pose, PoseStamped
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64, Int32, String
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from tf2_ros import Buffer
        from tf2_msgs.msg import TFMessage
        self.Pose, self.Float64, self.Int32, self.String = Pose, Float64, Int32, String
        self.ee = self.p['ee']
        self.buffer = Buffer()
        self.tf_subs = [
            self.node.create_subscription(TFMessage, self.name(self.ee.get('tf_topic', 'tf')),
                lambda m: self._transforms(m, False), 100),
            self.node.create_subscription(TFMessage, self.name(self.ee.get('tf_static_topic', 'tf_static')),
                lambda m: self._transforms(m, True), QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))]
        self.pubs = {s:self.node.create_publisher(Pose,self.name(t),10) for s,t in self.ee['topics'].items()}
        self.grip_pubs = {s:self.node.create_publisher(Float64,self.name(c['topic']),10) for s,c in self.p['grippers'].items()}
        self.subs = [self.node.create_subscription(JointState,self.name(self.ee.get('joint_state_topic','joint_states')),self._joints,10)]
        for side, topic in self.ee.get('feedback_topics', {}).items():
            self.feedback[side] = 0
            self.subs.append(self.node.create_subscription(PoseStamped,self.name(topic),lambda m,s=side:self._feedback(s),10))
        fsm = self.ee.get('fsm')
        if fsm:
            qos = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.subs.append(self.node.create_subscription(Int32,self.name(fsm['state_topic']),self._fsm,qos))
            self.fsm_pub = self.node.create_publisher(Int32,self.name(fsm['command_topic']),10)
        self.mode_pub = (self.node.create_publisher(String,self.name(self.ee['mode_topic']),10)
                         if self.ee.get('mode_commands') else None)

    def _transforms(self, msg, static):
        setter = self.buffer.set_transform_static if static else self.buffer.set_transform
        for transform in msg.transforms:
            setter(transform, 'sdg_replay')

    def _fsm(self, msg):
        self.fsm = int(msg.data)
        self.fsm_serial += 1

    def _feedback(self, side):
        self.feedback[side] += 1

    def _joints(self, msg):
        if not msg.position or not np.isfinite(msg.position).all():
            return
        self.joint_wall = time.monotonic()
        self.joint_samples += 1
        include = self.p['joints'].get('include', [])
        exclude = self.p['joints'].get('exclude', [])
        for name, value in zip(msg.name, msg.position):
            if not any(fnmatchcase(name, p) for p in include) or any(fnmatchcase(name, p) for p in exclude):
                continue
            lo, hi = self.joint_ranges.get(name,(value,value))
            self.joint_ranges[name] = min(lo,value), max(hi,value)

    def _start_executor(self):
        from rclpy.executors import SingleThreadedExecutor
        # /tf contains many separate transforms per simulation step. Draining a
        # small callback budget per Kit update can leave some links stale even
        # while /clock is fresh. Give this node its own executor; callbacks only
        # update ROS buffers/feedback and never access the Isaac stage.
        self._spin_error = None
        self._spin_stop = threading.Event()
        self._executor = SingleThreadedExecutor(context=self.node.context)
        self._executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self._spin_loop, name='sdg_replay_ros', daemon=True)
        self._spin_thread.start()

    def _spin_loop(self):
        try:
            while not self._spin_stop.is_set() and self.rclpy.ok():
                self._executor.spin_once(timeout_sec=.05)
        except Exception as exc:
            if not self._spin_stop.is_set():
                self._spin_error = exc

    def spin(self):
        # Called by Kit only to surface asynchronous ROS failures; never waits.
        error = getattr(self, '_spin_error', None)
        if error is not None:
            raise RuntimeError(f'回放 ROS 消息处理失败: {error}') from error

    def _switch(self, activate, deactivate):
        from controller_manager_msgs.srv import SwitchController
        req = SwitchController.Request()
        req.activate_controllers = activate
        req.deactivate_controllers = deactivate
        req.strictness = SwitchController.Request.STRICT
        req.timeout.sec = max(1, int(self.p['prepare_timeout_sec']))
        self.future = self.switch_client.call_async(req)

    def poll_ready(self):
        from controller_manager_msgs.srv import ListControllers
        self.spin()
        if self.ready:
            return True
        if self.phase == 'controllers':
            if self.list_client is None:
                self.phase = 'channels' if self.plan['drive']=='ee' else 'ready'
            elif self.future is None:
                if self.list_client.service_is_ready():
                    self.future = self.list_client.call_async(ListControllers.Request())
                return False
            elif not self.future.done():
                return False
            else:
                response = self.future.result()
                if response is None:
                    raise RuntimeError('控制器列表请求失败')
                states = {c.name:c.state for c in response.controller}
                missing = [n for n in self.cm_names if n not in states]
                if missing:
                    raise RuntimeError(f'配置的控制器未加载: {missing}')
                self.future = None
                if self.plan['drive']=='ee':
                    inactive = [n for n in self.cm_names if states[n]!='active']
                    if inactive:
                        raise RuntimeError(f'EE 所需控制器未 active: {inactive}；先恢复运控/重开场景')
                    self.phase = 'channels'
                else:
                    self.to_pause = [n for n in self.cm_names if states[n]=='active']
                    self.phase = 'pause' if self.to_pause else 'ready'
        if self.phase == 'pause':
            self.wait_reason = 'configured controllers yielding command ownership'
            if self.future is None:
                if self.switch_client.service_is_ready():
                    self._switch([], self.to_pause)
                    # Track requested ownership even on timeout; a late switch must be reported.
                    self.paused_controllers = list(self.to_pause)
                return False
            if not self.future.done():
                return False
            response = self.future.result()
            if response is None or not response.ok:
                raise RuntimeError('运控未确认让出控制权，拒绝直接关节回放')
            self.future = None
            self.phase = 'ready'
        if self.phase == 'channels':
            self.wait_reason = 'EE/gripper subscribers, fresh TF and joint feedback'
            if not all(p.get_subscription_count()>0 for p in [*self.pubs.values(),*self.grip_pubs.values()]):
                return False
            try:
                self.check_live()
                for side in self.pubs:
                    self.actual_pose(side)
            except Exception as exc:
                self.wait_reason = str(exc)
                return False
            fsm = self.ee.get('fsm')
            if fsm and (self.fsm is None or self.fsm_pub.get_subscription_count()==0):
                self.wait_reason = 'FSM latched feedback / command subscriber'
                return False
            if self.mode_pub:
                if self.mode_pub.get_subscription_count()==0:
                    self.wait_reason = 'mode command subscriber'
                    return False
                for value in self.ee['mode_commands']:
                    self.mode_pub.publish(self.String(data=str(value)))
            self.mode_at = time.monotonic()
            self.transitions = []
            if fsm and self.fsm != int(fsm['required_state']):
                self.transitions = list(fsm['transitions'])
                if self.fsm in self.transitions:
                    self.transitions = self.transitions[self.transitions.index(self.fsm)+1:]
            self.fsm_pending = None
            self.phase = 'fsm'
        if self.phase == 'fsm':
            self.wait_reason = 'FSM acknowledgement / mode settle'
            if self.fsm_pending is not None:
                state, serial = self.fsm_pending
                if self.fsm != state or self.fsm_serial <= serial:
                    return False
                self.fsm_pending = None
            if self.transitions:
                state = int(self.transitions.pop(0))
                self.fsm_pending = state, self.fsm_serial
                self.fsm_pub.publish(self.Int32(data=state))
                return False
            if time.monotonic()-self.mode_at < float(self.ee.get('mode_settle_sec', .5)):
                return False
            self.phase = 'ready'
        self.ready = self.phase == 'ready'
        return self.ready

    def transform(self, target, source):
        from rclpy.time import Time
        tf = self.buffer.lookup_transform(target, source, Time())
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec*1e-9
        now = self.node.get_clock().now().nanoseconds*1e-9
        # Zero is valid for static transforms. Dynamic data must use the same simulation clock.
        if stamp and (now-stamp > self.ee['max_tf_age_sec'] or stamp-now > self.ee['max_tf_age_sec']):
            raise RuntimeError(f'TF {source}->{target} 时间过期/超前: age={now-stamp:.3f}s')
        return tf

    def check_live(self):
        if time.monotonic()-self.joint_wall > float(self.ee.get('feedback_timeout_sec', 3.)):
            raise RuntimeError('缺少新鲜 joint_states，不能将目标发布冒充机器人执行')
        if self.episode.frame_id != self.ee['target_frame']:
            self.transform(self.ee['target_frame'], self.episode.frame_id)
        if not all(p.get_subscription_count()>0 for p in [*self.pubs.values(),*self.grip_pubs.values()]):
            raise RuntimeError('回放命令订阅者已断开')
        if self.sent_wall and time.monotonic()-self.sent_wall > float(self.ee.get('feedback_timeout_sec', 3.)):
            if any(count == 0 for count in self.feedback.values()):
                raise RuntimeError('没有控制器末端目标反馈，不能确认目标已被接受')

    def actual_pose(self, side):
        tf = self.transform(self.episode.frame_id, self.ee['tcp_frames'][side]).transform
        return np.array([tf.translation.x,tf.translation.y,tf.translation.z]), np.array([tf.rotation.w,tf.rotation.x,tf.rotation.y,tf.rotation.z])

    def publish_poses(self, poses):
        from tf2_geometry_msgs import do_transform_pose
        self.check_live()
        tf = (self.transform(self.ee['target_frame'], self.episode.frame_id)
              if self.episode.frame_id != self.ee['target_frame'] else None)
        for side,(pos,quat) in poses.items():
            msg = self.Pose()
            msg.position.x,msg.position.y,msg.position.z = map(float,pos)
            msg.orientation.w,msg.orientation.x,msg.orientation.y,msg.orientation.z = map(float,quat)
            if tf is not None:
                msg = do_transform_pose(msg,tf)
            self.pubs[side].publish(msg)
            self.sent[side] = self.sent.get(side,0)+1
        self.sent_wall = self.sent_wall or time.monotonic()

    def publish_grippers(self, frame):
        for side,sequence in self.plan['grippers'].items():
            value = float(sequence[frame])
            if self.sent_grips.get(side) != value:
                self.grip_pubs[side].publish(self.Float64(data=value))
                self.sent_grips[side] = value

    def begin_restore(self):
        self.future = None
        self.restoring = bool(self.paused_controllers)

    def poll_restore(self):
        self.spin()
        if not self.restoring:
            return True
        if self.future is None:
            if self.switch_client.service_is_ready():
                self._switch(list(self.paused_controllers), [])
            return False
        if not self.future.done():
            return False
        result = self.future.result()
        if result is None or not result.ok:
            raise RuntimeError('控制器恢复未得到成功确认')
        self.paused_controllers = []
        self.restoring = False
        return True

    def metrics(self):
        return dict(ee_messages=self.sent, target_feedback=self.feedback,
                    joint_samples=self.joint_samples,
                    joint_range={n:hi-lo for n,(lo,hi) in self.joint_ranges.copy().items()},
                    controllers_left_inactive=list(self.paused_controllers))

    def close(self):
        worker = getattr(self, '_spin_thread', None)
        if worker is not None:
            self._spin_stop.set()
            self._executor.wake()
            worker.join(timeout=1.)
            if worker.is_alive():
                raise RuntimeError('回放 ROS executor 未及时结束')
        executor = getattr(self, '_executor', None)
        if executor is not None:
            executor.remove_node(self.node)
            executor.shutdown(timeout_sec=0.)
        self.node.destroy_node()
