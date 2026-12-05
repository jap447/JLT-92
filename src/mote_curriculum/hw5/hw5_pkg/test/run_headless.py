#!/usr/bin/env python3
"""Run algorithm/adapter tests without ROS, using minimal message and clock doubles.

This does not test ROS transport, catkin, AMCL, map inflation (SciPy), or hardware.
Run controllers.test in the ROS environment as well before a physical trial.
"""
from pathlib import Path
import sys, types, unittest, importlib.util, math
from types import SimpleNamespace as NS
import numpy as np
root=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parents[2]; sys.path.insert(0,str(root/'hw5_pkg/src'))
def module(name, **attributes):
    m=types.ModuleType(name); m.__dict__.update(attributes); sys.modules[name]=m; return m
class Time:
    def __init__(self, seconds=0): self.seconds=seconds
    @staticmethod
    def now(): return Time(100)
    def to_sec(self): return self.seconds
    def __sub__(self, other): return Time(self.seconds-other.seconds)
    def __add__(self, other): return Time(self.seconds+other.seconds)
    def __lt__(self, other): return self.seconds<other.seconds
    def __eq__(self, other): return isinstance(other,Time) and self.seconds==other.seconds
class Pose:
    def __init__(self):
        self.position=NS(x=0.,y=0.,z=0.); self.orientation=NS(x=0.,y=0.,z=0.,w=1.)
class PoseStamped:
    def __init__(self): self.header=NS(stamp=Time(),frame_id=''); self.pose=Pose()
class PoseWithCovarianceStamped(PoseStamped):
    def __init__(self): super().__init__(); self.pose=NS(pose=Pose(),covariance=[0.]*36)
class Twist:
    def __init__(self): self.linear=NS(x=0.,y=0.,z=0.); self.angular=NS(x=0.,y=0.,z=0.)
class PathMessage:
    def __init__(self): self.header=NS(stamp=Time(),frame_id=''); self.poses=[]
class MapMetaData:
    def __init__(self,resolution=0.,width=0,height=0): self.resolution=resolution; self.width=width; self.height=height; self.origin=Pose()
class TriggerResponse:
    def __init__(self,success,message): self.success=success; self.message=message
module('rosunit')
module('rospy',Time=Time,Duration=Time,logerr=lambda *a:None,loginfo=lambda *a:None,logwarn=lambda *a:None,get_param=lambda *a:None,set_param=lambda *a:None,ServiceException=RuntimeError)
module('tf',transformations=NS(quaternion_from_euler=lambda x,y,z:(0.,0.,math.sin(z/2),math.cos(z/2)),euler_from_quaternion=lambda q:(0.,0.,math.atan2(2*(q[3]*q[2]+q[0]*q[1]),1-2*(q[1]**2+q[2]**2)))))
for package, attrs in [('geometry_msgs',dict(Vector3=NS,Twist=Twist,PoseStamped=PoseStamped,PoseWithCovarianceStamped=PoseWithCovarianceStamped)),('nav_msgs',dict(Path=PathMessage,OccupancyGrid=NS,MapMetaData=MapMetaData)),('std_msgs',dict(Float64=NS,Time=NS))]:
    child=module(package+'.msg',**attrs); module(package,msg=child)
child=module('std_srvs.srv',Trigger=NS,TriggerResponse=TriggerResponse,Empty=NS); module('std_srvs',srv=child)
np.random.seed(111)
suite=unittest.TestSuite()
for name in ('controller','pid','mpc','pure_pursuit_tests','pure_pursuit_runtime','adapters','runtime'):
    spec=importlib.util.spec_from_file_location('check_'+name,root/'hw5_pkg/test'/f'{name}.py')
    mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    suite.addTests(unittest.defaultTestLoader.loadTestsFromModule(mod))
result=unittest.TextTestRunner(verbosity=2).run(suite)
sys.exit(not result.wasSuccessful())
