"""Deterministic virtual conveyor, occupancy sensor and package inventory."""
from dataclasses import dataclass
from collections import Counter

ROUTES=('A','B','PALLET')
COLORS={'A':(.86,.24,.14),'B':(.12,.48,.92),'PALLET':(.95,.74,.15)}
@dataclass
class Package:
    id: int
    route: str
    x: float

class Conveyor:
    def __init__(self,c):
        self.c=c; self.reset()
    def reset(self):
        self.queue=[]; self.next_id=0; self.jammed=False; self.sensor_failed=False; self.jam_time=0.; self.counts=Counter({r:0 for r in ROUTES}); self.sorted={r:[] for r in ROUTES}
    def spawn(self,route):
        if route not in ROUTES: raise ValueError('Unknown route')
        if len(self.queue)>=self.c['queue_capacity']: return False
        x=self.c['feed_x']
        if self.queue and x-self.queue[-1].x<.14: return False
        self.next_id+=1; self.queue.append(Package(self.next_id,route,x)); return True
    def tick(self,dt,enabled):
        if not enabled: return
        if self.jammed:
            if self.queue: self.jam_time+=dt
            return
        self.jam_time=0.
        limit=self.c['pick_xy'][0]
        for p in self.queue:
            p.x=max(limit,p.x-self.c['belt_speed']*dt); limit=p.x+.14
    def sensor(self):
        return bool(self.queue and abs(self.queue[0].x-self.c['pick_xy'][0])<.001 and not self.sensor_failed)
    def take(self):
        if not self.sensor(): raise ValueError('No detected package at pickup')
        return self.queue.pop(0)
    def slot(self,route):
        return len(self.sorted[route])%self.c['station_capacity']
    def deposit(self,p):
        # A full batch is automatically collected before the next placement.
        if len(self.sorted[p.route])>=self.c['station_capacity']: self.sorted[p.route].clear()
        self.sorted[p.route].append(p); self.counts[p.route]+=1
    def clear_full(self,route):
        if len(self.sorted[route])>=self.c['station_capacity']: self.sorted[route].clear()

def slot_xy(c,route,slot):
    x,y=c['stations'][route]; return (x+(-.055 if slot%2==0 else .055),y+(-.055 if slot//2==0 else .055))
