"""Drive the local ROBOMINI training player in 40 ms increments."""
from pathlib import Path
import json, os, subprocess, tempfile, time
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent

def _unlocked(op,*args,**kwargs):
    for _ in range(20):
        try:
            return op(*args,**kwargs)
        except PermissionError:
            time.sleep(.002)
    return op(*args,**kwargs)

class Sim:
    def __init__(self):
        self.dir=Path(tempfile.mkdtemp(prefix='run-', dir=ROOT))
        self.log=self.dir/'game.log'
        startup=subprocess.STARTUPINFO()
        startup.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        startup.wShowWindow = subprocess.SW_HIDE
        self.proc=subprocess.Popen([ROOT/'Player/ROBOMINI2027.exe', '-batchmode','-force-d3d11','-screen-width','640','-screen-height','360','-screen-fullscreen','0','-logFile',self.log],cwd=ROOT/'Player',env={**os.environ,'ROBOMINI_IPC':str(self.dir)},startupinfo=startup)
        try:
            self._await('ready',40)
        except BaseException:
            self.close()
            raise
    def __enter__(self):
        return self
    def __exit__(self,*args):
        self.close()
    def _await(self,name,timeout):
        file=self.dir/name
        until=time.monotonic()+timeout
        while not file.exists():
            if self.proc.poll() is not None or time.monotonic()>until:
                raise RuntimeError(f'Unity did not return {name}. Log: {self.log}')
            time.sleep(.001)
        return file
    def _send(self,payload):
        temp=self.dir/'new.json'
        temp.write_text(json.dumps(payload,allow_nan=False),encoding='utf-8')
        _unlocked(temp.replace,self.dir/'cmd.json')
    def close(self):
        if self.proc.poll() is None:
            self._send({'quit':True})
            try:self.proc.wait(timeout=6)
            except subprocess.TimeoutExpired:
                self.proc.terminate()
                self.proc.wait(timeout=5)
    def reset(self,mode,speed=12.,balls=0,*,pending=None,lights=None,big_a=None,big_omega=None):
        mode={'random_fixed':'random','big':'large'}.get(mode,mode)
        if mode not in ('fixed','random','small','large'):raise ValueError(mode)
        return self.step(speed=speed,reset=mode,balls=balls,pending=pending,lights=lights,big_a=big_a,big_omega=big_omega)
    def step(self,yaw=None,pitch=None,speed=12.,fire=False,*,reset='',balls=0,
             pending=None,lights=None,big_a=None,big_omega=None):
        if lights is not None:
            lights=list(map(int,lights))
            if len(lights)!=5 or lights.count(1)>1 or not set(lights)<={0,1,2}:raise ValueError(lights)
            selected=lights.index(1) if 1 in lights else -1
            if pending is not None and pending!=selected:raise ValueError('pending does not agree with lights')
            pending=selected
        if pending is not None and pending not in range(-1,5):raise ValueError(pending)
        self._send(dict(yaw=float(yaw or 0),pitch=float(pitch or 0),setYaw=yaw is not None,
                        pending=int(pending) if pending is not None else -2,lights=lights or [],
                        big_a=float(big_a or 0),big_omega=float(big_omega or 0),
                        setPitch=pitch is not None,speed=float(speed),fire=bool(fire),reset=reset,balls=int(balls)))
        state=self._await('state.json',10)
        data=json.loads(_unlocked(state.read_text,encoding='utf-8-sig'))
        _unlocked(state.unlink)
        frame=cv2.imdecode(np.frombuffer(_unlocked((self.dir/'frame.jpg').read_bytes),dtype=np.uint8),cv2.IMREAD_COLOR)
        if frame is None:raise ValueError('Missing Unity image')
        return frame,data
