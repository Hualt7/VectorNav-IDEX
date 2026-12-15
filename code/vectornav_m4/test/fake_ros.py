"""A tiny stand-in for rclpy, tf2_ros and the message types, so our real node code can run offline.

Messages are delivered at once to every subscriber in the same process. Time is a fake clock.
Only what our nodes use is here.
"""
import os
import sys
import types


class Clock:
    t = 0.0


class _Now:
    def __init__(self, t):
        self.nanoseconds = int(t * 1e9)

    def to_msg(self):
        return types.SimpleNamespace(sec=int(self.nanoseconds // 1e9), nanosec=int(self.nanoseconds % 1e9))


class Bus:
    subs = {}
    nodes = []
    overrides = {}

    @classmethod
    def reset(cls):
        cls.subs, cls.nodes, cls.overrides = {}, [], {}
        Clock.t = 0.0
        Tf.frames, Tf.stamp = {}, None
        Tf.static = {}

    @classmethod
    def publish(cls, topic, msg):
        for cb in list(cls.subs.get(topic, [])):
            cb(msg)


class _Pub:
    def __init__(self, topic):
        self.topic = topic
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg)
        Bus.publish(self.topic, msg)


class _Logger:
    def __init__(self, name):
        self.name = name
        self.lines = []

    def _log(self, level, msg, **kw):
        self.lines.append((level, msg))

    def info(self, msg, **kw):
        self._log('info', msg)

    def warn(self, msg, **kw):
        self._log('warn', msg)

    warning = warn

    def error(self, msg, **kw):
        self._log('error', msg)


class Node:
    def __init__(self, name):
        self.name = name
        self.timers = []
        self.pub_topics = []
        self.logger = _Logger(name)
        Bus.nodes.append(self)

    def declare_parameter(self, name, default, descriptor=None):
        return types.SimpleNamespace(value=Bus.overrides.get(name, default))

    def create_publisher(self, typ, topic, qos):
        self.pub_topics.append(topic)
        return _Pub(topic)

    # the graph, as far as our nodes ask about it: every node that is still in Bus.nodes is alive
    def get_name(self):
        return self.name

    def get_node_names(self):
        return [n.name for n in Bus.nodes]

    def count_publishers(self, topic):
        return sum(n.pub_topics.count(topic) for n in Bus.nodes)

    def create_subscription(self, typ, topic, cb, qos):
        Bus.subs.setdefault(topic, []).append(cb)

    def create_timer(self, period, cb):
        self.timers.append([period, Clock.t + period, cb])

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: _Now(Clock.t))

    def get_logger(self):
        return self.logger

    def destroy_node(self):
        pass

    def run_timers(self):
        for tm in self.timers:
            while tm[1] <= Clock.t + 1e-9:
                tm[1] += tm[0]
                tm[2]()


class Tf:
    """Frames the fake world knows: name -> (x, y, yaw) in the map.

    stamp: the time on every transform. None = always fresh (the clock's time). A number = TF stood still then.
    """
    frames = {}
    stamp = None
    static = {}     # child frame -> the transform a StaticTransformBroadcaster sent


class Buffer:
    def lookup_transform(self, target, source, when):
        import math
        if target != 'map' or source not in Tf.frames:
            raise LookupError(source)
        x, y, yaw = Tf.frames[source]
        tr = types.SimpleNamespace(x=x, y=y, z=0.0)
        rot = types.SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        header = types.SimpleNamespace(stamp=_Now(Clock.t if Tf.stamp is None else Tf.stamp).to_msg())
        return types.SimpleNamespace(header=header, transform=types.SimpleNamespace(translation=tr, rotation=rot))


class TransformListener:
    def __init__(self, buf, node):
        pass


class StaticTransformBroadcaster:
    def __init__(self, node):
        pass

    def sendTransform(self, transforms):
        for t in (transforms if isinstance(transforms, list) else [transforms]):
            Tf.static[t.child_frame_id] = t


def _msg(name, **fields):
    def init(self, **kw):
        for k, v in fields.items():
            setattr(self, k, v() if callable(v) else v)
        for k, v in kw.items():
            setattr(self, k, v)
    return type(name, (), {'__init__': init})


def _ns(**kw):
    return lambda: types.SimpleNamespace(**{k: (v() if callable(v) else v) for k, v in kw.items()})


Vector3 = _ns(x=0.0, y=0.0, z=0.0)
Quat = _ns(x=0.0, y=0.0, z=0.0, w=1.0)
Header = _ns(frame_id='', stamp=None)
Pose = _ns(position=Vector3, orientation=Quat)


def _range_msg():
    r = _msg('Range', header=Header, radiation_type=0, field_of_view=0.0, min_range=0.0, max_range=0.0, range=0.0)
    r.ULTRASOUND, r.INFRARED = 0, 1
    return r


def install():
    """Put the fakes in sys.modules before importing our nodes."""
    m = {}
    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda **kw: None
    rclpy.ok = lambda: True
    rclpy.shutdown = lambda: None
    rclpy.spin = lambda node: None
    m['rclpy'] = rclpy
    m['rclpy.node'] = types.SimpleNamespace(Node=Node)
    m['rclpy.qos'] = types.SimpleNamespace(QoSProfile=lambda **kw: None, DurabilityPolicy=types.SimpleNamespace(
        TRANSIENT_LOCAL=1), ReliabilityPolicy=types.SimpleNamespace(RELIABLE=1), qos_profile_sensor_data=None)
    m['rclpy.time'] = types.SimpleNamespace(Time=lambda: None)
    m['rclpy.signals'] = types.SimpleNamespace(SignalHandlerOptions=types.SimpleNamespace(NO=0))
    m['rcl_interfaces'] = types.ModuleType('rcl_interfaces')
    m['rcl_interfaces.msg'] = types.SimpleNamespace(ParameterDescriptor=lambda **kw: None)
    m['tf2_ros'] = types.SimpleNamespace(Buffer=Buffer, TransformListener=TransformListener,
                                         StaticTransformBroadcaster=StaticTransformBroadcaster)
    m['std_msgs'] = types.ModuleType('std_msgs')
    m['std_msgs.msg'] = types.SimpleNamespace(
        Bool=_msg('Bool', data=False), String=_msg('String', data=''), Float32=_msg('Float32', data=0.0),
        Float32MultiArray=_msg('Float32MultiArray', data=list, layout=_ns(dim=list, data_offset=0)),
        MultiArrayDimension=_msg('MultiArrayDimension', label='', size=0, stride=0))
    m['geometry_msgs'] = types.ModuleType('geometry_msgs')
    m['geometry_msgs.msg'] = types.SimpleNamespace(
        Twist=_msg('Twist', linear=Vector3, angular=Vector3),
        PoseStamped=_msg('PoseStamped', header=Header, pose=Pose),
        TransformStamped=_msg('TransformStamped', header=Header, child_frame_id='',
                              transform=_ns(translation=Vector3, rotation=Quat)))
    m['nav_msgs'] = types.ModuleType('nav_msgs')
    m['nav_msgs.msg'] = types.SimpleNamespace(
        OccupancyGrid=_msg('OccupancyGrid', header=Header, data=list,
                           info=_ns(resolution=0.05, width=0, height=0,
                                    origin=_ns(position=Vector3, orientation=Quat))),
        Path=_msg('Path', header=Header, poses=list),
        Odometry=_msg('Odometry', pose=_ns(pose=Pose)))
    m['sensor_msgs'] = types.ModuleType('sensor_msgs')
    m['sensor_msgs.msg'] = types.SimpleNamespace(
        LaserScan=_msg('LaserScan', header=Header, ranges=list, angle_min=0.0, angle_increment=0.0),
        Image=_msg('Image', height=0, width=0, encoding='16UC1', is_bigendian=0, step=0, data=b''),
        CameraInfo=_msg('CameraInfo', k=list, width=0, height=0),
        Imu=_msg('Imu', header=Header, angular_velocity=Vector3),
        Range=_range_msg())
    sys.modules.update(m)


class Thing:
    """A launch action or substitution that only remembers what it was given."""

    def __init__(self, *args, **kw):
        self.args, self.kw = args, kw


def install_launch(share='/no/such/share'):
    """Stand-ins for launch and launch_ros: enough to load our launch files and look at what they declare.

    A launch configuration is looked up in a plain dict that plays the launch context.
    """
    def kind(name, **extra):
        return type(name, (Thing,), extra)
    conf = kind('LaunchConfiguration', perform=lambda self, context: context[self.args[0]])
    actions = {n: kind(n) for n in ('DeclareLaunchArgument', 'IncludeLaunchDescription', 'LogInfo', 'OpaqueFunction',
                                    'TimerAction', 'EmitEvent', 'ExecuteProcess', 'RegisterEventHandler')}
    m = {'launch': types.SimpleNamespace(LaunchDescription=kind('LaunchDescription')),
         'launch.actions': types.SimpleNamespace(**actions),
         'launch.event_handlers': types.SimpleNamespace(OnProcessExit=kind('OnProcessExit')),
         'launch.events': types.SimpleNamespace(Shutdown=kind('Shutdown')),
         'launch.conditions': types.SimpleNamespace(IfCondition=kind('IfCondition')),
         'launch.launch_description_sources': types.SimpleNamespace(
             PythonLaunchDescriptionSource=kind('PythonLaunchDescriptionSource')),
         'launch.substitutions': types.SimpleNamespace(LaunchConfiguration=conf),
         'launch_ros': types.ModuleType('launch_ros'),
         'launch_ros.actions': types.SimpleNamespace(Node=kind('Node')),
         'launch_ros.parameter_descriptions': types.SimpleNamespace(ParameterValue=kind('ParameterValue')),
         'ament_index_python': types.ModuleType('ament_index_python'),
         'ament_index_python.packages': types.SimpleNamespace(
             get_package_share_directory=lambda name: os.path.join(share, name))}
    sys.modules.update(m)
