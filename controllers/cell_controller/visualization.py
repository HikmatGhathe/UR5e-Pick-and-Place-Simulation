"""Supervisor-driven package display and live operator HUD."""
from conveyor import COLORS, ROUTES, slot_xy
class Visualization:
    def __init__(self,robot,c):
        self.robot=robot; self.c=c; self.pool=[]
        for i in range(24):
            p=robot.getFromDef(f'PACKAGE_{i}'); color=robot.getFromDef(f'COLOR_{i}')
            if p is None or color is None:raise RuntimeError('Missing package pool nodes')
            self.pool.append((p.getField('translation'),color.getField('baseColor')))
    def draw(self,cell):
        c=self.c; z=c['surface_height']+c['box_size'][2]/2; packages=[]
        for p in cell.belt.queue:packages.append((p.route,[p.x,c['pick_xy'][1],z]))
        if cell.held:
            # Box center is half a box height beyond the measured tool marker.
            center=cell.arm.tcp_position()+cell.arm.tcp_rotation()[:,2]*c['box_size'][2]/2
            packages.append((cell.held.route,center.tolist()))
        for route in ROUTES:
            for i,p in enumerate(cell.belt.sorted[route]):packages.append((route,[*slot_xy(c,route,i),z]))
        for i,(p,color) in enumerate(self.pool):
            if i<len(packages):
                route,xyz=packages[i];p.setSFVec3f(list(xyz));color.setSFColor(list(COLORS[route]))
            else:p.setSFVec3f([0,0,-10])
        status='E-STOP' if cell.estop else 'FAULT' if cell.fault else 'RUN' if cell.enabled else 'STOP'
        mode='AUTO' if cell.auto else 'MANUAL'
        rows=[('UR5e  /  INDUSTRIAL SORTING CELL',0xffffff,.033),
              (f'{status} | {mode} | {cell.state} | Auto feed: {cell.autofeed}',0xff6868 if cell.fault else 0x7de9a4 if cell.enabled else 0xffd26b,.025),
              (f'A (red): {cell.belt.counts["A"]}    B (blue): {cell.belt.counts["B"]}    Pallet (yellow): {cell.belt.counts["PALLET"]}    Queue: {len(cell.belt.queue)}',0xffffff,.024),
              (f'Photoeye: {int(cell.belt.sensor())}   Selected: {cell.selected}   Gripper: {cell.held.id if cell.held else "empty"}',0xffffff,.023),
              (cell.fault or cell.note,0xff8a70 if cell.fault else 0xd4e3ed,.024)]
        for i,(text,color,size) in enumerate(rows):self.robot.setLabel(i,text,.025,.02+i*.043,size,color,0.,'Arial')
        self.robot.setLabel(5,'S Start   X Stop   R Reset   E E-stop   M Mode   G Single cycle',.025,.88,.023,0xffffff,0.,'Arial')
        self.robot.setLabel(6,'1/2/3 Route   N Add box   F Auto feed   J Jam   K Sensor fault',.025,.925,.023,0xffffff,0.,'Arial')
