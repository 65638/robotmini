"""Lockstep Unity test. Python transports frames/commands and runs only the referee."""
import json, os, random, subprocess, time, sys
from pathlib import Path
from paths import ROOT, MODEL
from refplayer.bridge import Sim
from robomini_sim.rune_state_machine import RuneStateMachine
from robomini_sim.geometry import base_angles_rad

MODES = [('fixed',1),('random_fixed',1),('small',2),('big',3)]
FIELDS = ('frame move yaw pitch arm fire source speed obs conf x y pose tx ty tz '
          'rx ry rz error predicted u v orbit hud_yaw hud_pitch lead omega alpha infer').split()

def step_cpp(proc, image, state):
    # No referee, target coordinates, schedule or shot history enter the vision process.
    proc.stdin.write(f"{image.as_posix()} {state['yaw']} {state['pitch']} {state['ammo']}\n")
    proc.stdin.flush()
    for line in proc.stdout:
        if line.startswith('LIVE '):
            return dict(zip(FIELDS, map(float,line.split()[1:]),strict=True))
    raise RuntimeError(f'autoaim_learn stopped ({proc.poll()})')

def play(sim, ref, root, stage, mode, start):
    assert ref.mode==stage
    folder=root/stage
    folder.mkdir()
    def scene():
        return dict(lights=ref.lights(), big_a=ref.a, big_omega=ref.omega)
    _,state=sim.reset(stage, **scene())
    image=(sim.dir/'frame.jpg').relative_to(ROOT)
    env=os.environ.copy()
    extra_paths=[p for p in [os.environ.get('MSYS2_BIN','C:/msys64/ucrt64/bin'), os.environ.get('CUDA_LIB_DIR','')] if p]
    env['PATH']=os.pathsep.join(extra_paths + [env['PATH']])
    assert abs(state['camera'][0]-2.0454042)<1e-4 and abs(state['forward'][1]-.17396128)<1e-4
    process=subprocess.Popen([str(ROOT/'autoaim_learn.exe'),'--unity',str(mode),
                              str(folder/'canvas.bgr'),str(MODEL)],
                             stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,env=env)
    fired, judged=set(),set()
    end=420
    try:
        with (folder/'frames.jsonl').open('w',encoding='utf8') as log:
            for i in range(1,421):
                if state['error']: raise RuntimeError(state['error'])
                events=[]
                for shot in state['shots']:
                    sid=shot['id']
                    if sid not in fired:
                        fired.add(sid)
                        ref.on_shot(ball=str(sid),now=start+shot['fired_at'])
                    if sid in judged or shot['status']=='in_flight': continue
                    judged.add(sid)
                    if shot['status']=='hit':
                        stamp=start+shot['impact_at']
                        ref.tick(stamp)
                        ev=ref.on_hit(int(shot['target'].split('_')[1]),ball=str(sid),
                                      speed=shot['speed_mps'],stamp=stamp,now=stamp)
                        assert ev.valid,ev
                        events.append(vars(ev))
                    print(stage,i,sid,shot['status'],shot['target'],ref.stage_hits,flush=True)
                ref.tick(start+state['time'])
                if ref.stage_completed or state['ammo']==0 and len(judged)==len(fired):
                    end=min(end,i+15)
                cmd=step_cpp(process,image,state)
                assert cmd['frame']==i
                packet=dict(frame=i,stage=stage,cmd=cmd,sim=state,events=events,
                            hits=ref.stage_hits,complete=ref.stage_completed,counts=ref.mode_hits)
                print(json.dumps(packet,ensure_ascii=False,allow_nan=False),file=log,flush=True)
                if i>=end: break
                # Forward C++'s message verbatim. Unity handles actuator limits and contacts.
                _,state=sim.step(cmd['yaw'] if cmd['move'] else None,
                                 cmd['pitch'] if cmd['move'] else None,
                                 cmd['speed'],bool(cmd['fire']),**scene())
    finally:
        process.stdin.close()
        process.wait(timeout=10)
        if process.returncode: raise RuntimeError(process.returncode)
    assert (folder/'canvas.bgr').stat().st_size == i*640*360*3
    print('END',stage,len(fired),ref.stage_hits,i,flush=True)
    return start+state['time']

if __name__=='__main__':
    os.chdir(ROOT)
    output=Path(time.strftime('live-%Y%m%d-%H%M%S'))
    output.mkdir()
    print(output,flush=True)
    ref=RuneStateMachine(auto_advance=False,require_direct=True,rng=random.Random(2027),
                         target_base_angles=base_angles_rad('blue'))
    now=0.
    with Sim() as sim:
        for stage,mode in MODES:
            now=play(sim,ref,output,stage,mode,now)
            if not ref.stage_completed: break
            if stage!='big': ref.advance(now=now)
    print(ref.mode_hits, 'balls',ref.balls_fired,flush=True)
