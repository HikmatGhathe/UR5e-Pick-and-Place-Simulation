"""Simulation-independent cell FSM and motion sequencing."""
import logging
import numpy as np
from kinematics import ik, fk
from trajectory import duration, interpolate, validate_path
from conveyor import Conveyor, ROUTES, slot_xy
from sensors import PackageSensors

class Cell:
    def __init__(self,c,arm):
        self.c=c; self.arm=arm; self.belt=Conveyor(c); self.sensors=PackageSensors(self.belt); self.log=logging.getLogger('cell')
        self.auto=True; self.autofeed=True; self.enabled=False; self.estop=False; self.fault=''; self.state='STOPPED'; self.selected='A'; self.held=None; self.route=None; self.motion=None; self.feed_timer=0.; self.feed_index=0; self.single=False; self.pick_wait=0.; self.needs_home=True; self.dwell=0.; self.note='Press S to start'
        self.arm.grip(False)
    def transition(self,s):
        self.log.info('%s -> %s',self.state,s); self.state=s
    def fail(self,msg):
        self.fault=msg; self.enabled=False; self.arm.hold(); self.transition('FAULT'); self.log.error(msg)
    def command(self,k):
        if k in '123': self.selected=ROUTES[int(k)-1]
        elif k=='N':
            if not self.estop and not self.fault: self.note='Package added' if self.belt.spawn(self.selected) else 'Feed occupied / queue full'
        elif k=='S' and not self.estop and not self.fault:
            self.enabled=True; self.note='Running'
        elif k=='X': self.enabled=False; self.arm.hold(); self.note='Paused; S resumes'
        elif k=='E': self.estop=True; self.fail('Simulated E-STOP; R to reset')
        elif k=='R':
            self.enabled=False; self.estop=False; self.fault=''; self.belt.reset(); self.held=None; self.route=None; self.motion=None; self.needs_home=True; self.single=False; self.feed_timer=0.; self.pick_wait=0.; self.dwell=0.; self.arm.hold(); self.arm.grip(False); self.transition('STOPPED'); self.note='Reset; press S'
        elif k=='M':
            if self.held is None and self.motion is None and self.state in ('WAIT','STOPPED'):
                self.auto=not self.auto; self.single=False; self.note='AUTO' if self.auto else 'MANUAL: N then G'
            else: self.note='Mode change only while idle'
        elif k=='G' and not self.auto and not self.fault and not self.estop:
            self.single=True; self.enabled=True; self.note='Single cycle armed'
        elif k=='F': self.autofeed=not self.autofeed
        elif k=='J': self.belt.jammed=not self.belt.jammed; self.note='Jam ON' if self.belt.jammed else 'Jam OFF'
        elif k=='K': self.belt.sensor_failed=not self.belt.sensor_failed; self.note='Sensor failure ON' if self.belt.sensor_failed else 'Sensor healthy'
    def pose(self,xy,z): return [*xy,z-self.c['base_height']]
    def move(self,xy,z,next_state):
        a=self.arm.read(); theta=np.arctan2(xy[1],xy[0])+np.pi-np.arcsin(.1333/np.linalg.norm(xy)); seed=np.array([theta,-1.3,1.8,-2.1,-np.pi/2,theta-1.5*np.pi]); b=ik(self.pose(xy,z),seed); validate_path(a,b)
        self.motion={'a':a,'b':b,'t':0.,'duration':duration(a,b,self.c['joint_speed'],self.c['joint_acceleration']),'next':next_state,'wait':0.}; self.transition('MOVING')
    def advance_motion(self,dt):
        m=self.motion; m['t']=min(m['duration'],m['t']+dt); self.arm.target(interpolate(m['a'],m['b'],m['t']/m['duration']))
        if m['t']>=m['duration']:
            if np.max(np.abs(self.arm.read()-m['b']))<.012:
                self.motion=None; self.transition(m['next']); self.dwell=0.
            else:
                m['wait']+=dt
                if m['wait']>3.: self.fail('Joint motion timeout')
    def tick(self,dt):
        if not self.enabled or self.fault: return
        try:
            self._tick(dt)
        except (ValueError,RuntimeError) as e: self.fail(str(e))
    def _tick(self,dt):
        c=self.c; pick=c['pick_xy']; high=c['clearance_z']; top=c['surface_height']+c['box_size'][2]
        self.belt.tick(dt,True)
        if self.belt.jam_time>3: self.fail('Conveyor jam timeout'); return
        if self.belt.queue and abs(self.belt.queue[0].x-pick[0])<.001 and self.belt.sensor_failed:
            self.pick_wait+=dt
            if self.pick_wait>3: self.fail('Pickup sensor timeout'); return
        else: self.pick_wait=0.
        if self.auto and self.autofeed:
            self.feed_timer+=dt
            if self.feed_timer>=c['feed_interval'] and self.belt.spawn(ROUTES[self.feed_index%3]): self.feed_index+=1; self.feed_timer=0.
        if self.motion: self.advance_motion(dt); return
        if self.needs_home:
            self.needs_home=False; self.move(pick,high,'WAIT'); return
        if self.state=='WAIT':
            if (self.auto or self.single) and self.belt.sensor():
                self.route=self.sensors.classify(); self.arm.grip(False); self.move(pick,top,'GRASP')
        elif self.state=='GRASP':
            self.arm.grip(True); self.dwell+=dt
            if self.dwell>=.4:
                self.held=self.belt.take(); self.move(pick,high,'TRANSFER')
        elif self.state=='TRANSFER':
            self.belt.clear_full(self.route); self.drop=slot_xy(c,self.route,self.belt.slot(self.route)); self.move(self.drop,high,'LOWER')
        elif self.state=='LOWER': self.move(self.drop,top,'RELEASE')
        elif self.state=='RELEASE':
            self.arm.grip(False); self.dwell+=dt
            if self.dwell>=.4:
                self.belt.deposit(self.held); self.held=None; self.move(self.drop,high,'RETURN')
        elif self.state=='RETURN': self.move(pick,high,'CYCLE_DONE')
        elif self.state=='CYCLE_DONE':
            self.route=None; self.single=False; self.transition('WAIT')
