"""Offline unit/integration tests. Webots API is not emulated here."""
import unittest,sys,json,math
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'controllers/cell_controller'))
from kinematics import fk, ik, jacobian, DOWN, rotation_error
from trajectory import interpolate, duration, validate_path, guard
from conveyor import Conveyor, ROUTES
from cell import Cell
from sensors import PackageSensors
C=json.loads((ROOT/'controllers/cell_controller/config.json').read_text())
class FakeArm:
    def __init__(self):self.q=np.zeros(6);self.closed=False;self.holds=0
    def read(self):return self.q.copy()
    def target(self,q):self.q=np.array(q)
    def grip(self,closed):self.closed=closed
    def hold(self):self.holds+=1

def until(c,cond,limit=25000):
    for _ in range(limit):
        c.tick(.032)
        if cond():return
        if c.fault:raise AssertionError(c.fault)
    raise AssertionError('Simulation did not reach expected condition')
class Tests(unittest.TestCase):
    def test_fk_ik(self):
        p=[.5,-.28,.42];q=ik(p,[2.4,-1.3,1.8,-2.1,-math.pi/2,-2.3]); t=fk(q)
        self.assertLess(np.linalg.norm(t[:3,3]-p),.0003);self.assertLess(np.linalg.norm(t[:3,:3]-DOWN),.003)
    def test_jacobian(self):
        q=np.array([.5,-1.3,1.5,-.6,-1.4,.7]);j=jacobian(q);eps=1e-6
        for i in range(6):
            v=q.copy();v[i]+=eps
            self.assertLess(np.linalg.norm((fk(v)[:3,3]-fk(q)[:3,3])/eps-j[:3,i]),2e-6)
            self.assertLess(np.linalg.norm(rotation_error(fk(v)[:3,:3],fk(q)[:3,:3])/eps-j[3:,i]),2e-4)
    def test_unreachable(self):
        with self.assertRaises(ValueError):ik([2.,0,.2],np.zeros(6))
    def test_trajectory(self):
        a=np.zeros(6);b=np.ones(6);T=duration(a,b,.9,2.)
        points=np.array([interpolate(a,b,u) for u in np.linspace(0,1,1001)])
        self.assertTrue(np.allclose(points[0],a));self.assertTrue(np.allclose(points[-1],b));self.assertLessEqual(np.max(abs(np.diff(points,axis=0)))/(T/1000),.901)
        with self.assertRaises(ValueError):guard(np.ones(6)*7)
    def test_conveyor_and_color(self):
        b=Conveyor(C);s=PackageSensors(b);self.assertTrue(b.spawn('A'));self.assertFalse(b.spawn('B'))
        for _ in range(20):b.tick(.1,True)
        self.assertTrue(b.spawn('B'))
        for _ in range(50):b.tick(.1,True)
        self.assertTrue(s.present());self.assertEqual(s.classify(),'A');self.assertGreaterEqual(b.queue[1].x-b.queue[0].x,.139);self.assertEqual(b.take().route,'A')
    def test_15_cycles(self):
        c=Cell(C,FakeArm());c.command('S');until(c,lambda:min(c.belt.counts.values())>=5)
        self.assertEqual(sum(c.belt.counts.values()),15);self.assertLessEqual(len(c.belt.queue),6);self.assertLessEqual(max(map(len,c.belt.sorted.values())),4)
    def test_stop_resume(self):
        c=Cell(C,FakeArm());c.command('S');until(c,lambda:c.held is not None);q=c.arm.read();p=c.held.id;c.command('X')
        for _ in range(100):c.tick(.032)
        self.assertTrue(np.array_equal(q,c.arm.read()));self.assertEqual(p,c.held.id);c.command('S');until(c,lambda:c.belt.counts['A']==1)
    def test_emergency_reset(self):
        c=Cell(C,FakeArm());c.command('S');until(c,lambda:c.held is not None);c.command('E');self.assertTrue(c.estop);self.assertFalse(c.enabled);c.command('S');self.assertFalse(c.enabled);c.command('R');self.assertFalse(c.enabled);self.assertIsNone(c.held);c.command('S');until(c,lambda:c.belt.counts['A']==1)
    def test_jam(self):
        c=Cell(C,FakeArm());c.command('N');c.command('J');c.command('S');until(c,lambda:bool(c.fault));self.assertIn('jam',c.fault);c.command('R');c.command('S');until(c,lambda:c.belt.counts['A']==1)
    def test_sensor_fault(self):
        c=Cell(C,FakeArm());c.command('N');c.command('K');c.command('S');until(c,lambda:bool(c.fault));self.assertIn('sensor',c.fault);c.command('R');c.command('S');until(c,lambda:c.belt.counts['A']==1)
    def test_manual(self):
        c=Cell(C,FakeArm());c.command('M');c.command('2');c.command('N');c.command('S');until(c,lambda:c.state=='WAIT' and c.belt.sensor());self.assertEqual(sum(c.belt.counts.values()),0);c.command('G');until(c,lambda:c.belt.counts['B']==1);until(c,lambda:c.state=='WAIT');self.assertFalse(c.single)
    def test_world_structure(self):
        w=(ROOT/'worlds/sorting_cell.wbt').read_text();self.assertEqual(w.count('HingeJoint {'),6);self.assertEqual(w.count('SliderJoint {'),2);self.assertEqual(w.count('DEF PACKAGE_'),24);self.assertEqual(w.count('{'),w.count('}'));self.assertEqual(w.count('['),w.count(']'))
        for i in range(1,7):self.assertIn(f'name "joint_{i}"',w);self.assertIn(f'name "encoder_{i}"',w)
if __name__=='__main__':unittest.main()
