"""Entry point executed by Webots. All controls are simulation-only."""
import json, logging, traceback
from pathlib import Path
from controller import Supervisor
from robot_arm import RobotArm
from cell import Cell
from visualization import Visualization

def main():
    here=Path(__file__).resolve().parent
    logging.basicConfig(level=logging.INFO,format='%(asctime)s %(levelname)s %(message)s',handlers=[logging.StreamHandler(),logging.FileHandler(here/'cell.log',mode='w',encoding='utf-8')])
    c=json.loads((here/'config.json').read_text()); robot=Supervisor(); step=int(robot.getBasicTimeStep()); dt=step/1000.; kb=robot.getKeyboard();kb.enable(step)
    arm=RobotArm(robot,step,c); visual=Visualization(robot,c)
    if robot.step(step)==-1:return
    cell=Cell(c,arm); previous=set(); frame=0
    try:arm.check_model()
    except RuntimeError as e:cell.fail(str(e))
    while robot.step(step)!=-1:
        keys=set(); k=kb.getKey()
        while k!=-1:
            code=k&0xffff
            if 32<=code<=126:keys.add(chr(code).upper())
            k=kb.getKey()
        # Emergency stop takes precedence if simultaneous commands are pressed.
        new=keys-previous
        if 'E' in new:cell.command('E')
        else:
            for key in sorted(new):cell.command(key)
        previous=keys;cell.tick(dt);visual.draw(cell);frame+=1
        if frame%32==0 and not cell.fault:
            try:arm.check_model()
            except RuntimeError as e:cell.fail(str(e))
if __name__=='__main__':
    try:main()
    except Exception:traceback.print_exc();raise
