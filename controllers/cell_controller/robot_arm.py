"""Webots adapter: motors, encoders, TCP marker and visual parallel gripper."""
import numpy as np
from kinematics import fk

class RobotArm:
    def __init__(self,robot,step,c):
        self.robot=robot; self.c=c; self.motors=[robot.getDevice(f'joint_{i}') for i in range(1,7)]; self.enc=[robot.getDevice(f'encoder_{i}') for i in range(1,7)]; self.fingers=[robot.getDevice(f'finger_{i}') for i in range(2)]
        self.tcp=robot.getFromDef('TCP')
        if self.tcp is None or any(x is None for x in self.motors+self.enc+self.fingers): raise RuntimeError('Missing robot device or TCP marker')
        for s in self.enc:s.enable(step)
        for m in self.motors:m.setVelocity(1.25);m.setPosition(0.)
        for m in self.fingers:m.setVelocity(.10);m.setPosition(0.)
    def read(self):return np.array([s.getValue() for s in self.enc])
    def target(self,q):
        for m,x in zip(self.motors,q):m.setPosition(float(x))
    def hold(self):self.target(self.read())
    def grip(self,closed):
        for m in self.fingers:m.setPosition(.023 if closed else 0.)
    def tcp_position(self):return np.asarray(self.tcp.getPosition())
    def tcp_rotation(self):return np.asarray(self.tcp.getOrientation()).reshape(3,3)
    def check_model(self):
        t=fk(self.read()); expected=t[:3,3]+[0,0,self.c['base_height']]; actual=self.tcp_position()
        if np.linalg.norm(actual-expected)>.025 or np.linalg.norm(self.tcp_rotation()-t[:3,:3])>.12: raise RuntimeError(f'DH/world TCP mismatch: actual {actual.round(3)} expected {expected.round(3)}')
