"""No real rclpy Node is initialized. Every ROS module/publisher below is a fake."""
import importlib
import sys
import time
from types import SimpleNamespace as NS


def test_ros_command_owner_no_publish_by_default_and_conflict_stop(monkeypatch):
    class Twist:
        def __init__(self): self.linear=NS(x=0.,y=0.,z=0.);self.angular=NS(x=0.,y=0.,z=0.)
    class Publisher:
        def __init__(self):self.sent=[]
        def publish(self,msg):self.sent.append((msg.linear.x,msg.linear.y,msg.angular.z))
    class FakeNode:
        def __init__(self,name):self.name=name;self.params={};self.created=[];self.conflict=False
        def declare_parameter(self,name,value):self.params[name]=value
        def get_parameter(self,name):return NS(value=self.params[name])
        def create_timer(self,*args):pass
        def get_logger(self):return NS(info=lambda message:None)
        def get_name(self):return self.name
        def get_namespace(self):return '/'
        def get_subscriptions_info_by_topic(self,topic):return [NS(topic_type='geometry_msgs/msg/Twist')]
        def get_publishers_info_by_topic(self,topic):
            if topic=='/dynamuhsim/cmd_vel':
                if self.conflict:return [NS(node_name='other_teleop',node_namespace='/',topic_type='geometry_msgs/msg/Twist')]
                return [NS(node_name=self.name,node_namespace='/',topic_type='geometry_msgs/msg/Twist')] if self.created else []
            return [NS(topic_type='geometry_msgs/msg/Twist' if topic=='/cmd_vel' else 'diagnostic_msgs/msg/DiagnosticArray')]
        def create_publisher(self,*args):
            pub=Publisher();self.created.append(pub);return pub
        def create_subscription(self,*args):return NS()
    monkeypatch.setitem(sys.modules,'rclpy.node',NS(Node=FakeNode))
    monkeypatch.setitem(sys.modules,'rclpy.qos',NS(QoSProfile=lambda **kw:NS(**kw),ReliabilityPolicy=NS(BEST_EFFORT=1),DurabilityPolicy=NS(VOLATILE=1),HistoryPolicy=NS(KEEP_LAST=1)))
    monkeypatch.setitem(sys.modules,'geometry_msgs.msg',NS(Twist=Twist))
    monkeypatch.setitem(sys.modules,'diagnostic_msgs.msg',NS(DiagnosticArray=object))
    sys.modules.pop('dynamuhsim_control.ros_node',None)
    module=importlib.import_module('dynamuhsim_control.ros_node')
    try:
        disabled=module.CommandOwner();disabled.discover();disabled.tick()
        assert disabled.created==[]
        node=module.CommandOwner(enable_output=True);node.discover()
        assert len(node.created)==1
        node.agent=True;node.safety_ok=True;node.diag_at=time.monotonic();node.waiting_zero=True;node.tick()
        assert node.created[0].sent[-1]==(0,0,0)
        node.waiting_zero=False;node.tick()
        lease=node.policy.claim('manual');node.policy.submit(lease,1,(.05,0,0));node.tick()
        assert node.created[0].sent[-1]==(.05,0,0)
        count=len(node.created[0].sent);node.conflict=True;node.tick()
        assert len(node.created[0].sent)==count and node.policy.state=='FAULT'
        assert node.policy.output()==(0,0,0)
        node.conflict=False;node.tick()
        assert node.created[0].sent[-1]==(0,0,0)
    finally:sys.modules.pop('dynamuhsim_control.ros_node',None)
