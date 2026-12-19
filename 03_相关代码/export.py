"""Encode the saved C++ image buffers in stage order and verify the release logs."""
from pathlib import Path
import sys, json, math, csv, subprocess, shutil
import numpy as np
from run import MODES

def export(root,out):
    out.mkdir(exist_ok=True,parents=True)
    stages=[]
    offset=0
    evidence=[]
    for (key,_),title in zip(MODES,['固定靶','随机固定靶','小能量机关','大能量机关']):
        folder=root/key
        rows=[json.loads(x) for x in (folder/'frames.jsonl').read_text(encoding='utf8').splitlines()]
        raw=folder/'canvas.bgr'
        assert raw.stat().st_size==len(rows)*640*360*3
        frames=np.memmap(raw,np.uint8,'r',shape=(len(rows),360,640,3))
        shots=rows[-1]['sim']['shots']
        fires=[r for r in rows if r['cmd']['fire']]
        accepted={int(ev['ball']) for r in rows for ev in r['events'] if ev['valid']}
        assert len(fires)==len(shots)
        for release,shot in zip(fires,shots):
            source=int(release['cmd']['source'])
            c=rows[source-1]['cmd']
            assert release['frame']==source+1 and c['arm'] and c['move'] and c['pose'] and c['predicted']
            assert c['yaw']==-c['hud_yaw'] and c['pitch']==c['hud_pitch']
            assert abs(shot['fired_at']-release['sim']['time'])<.001
            assert shot['control']=='autonomous'
            assert abs(shot['yaw_deg']-c['yaw'])<.001 and abs(shot['pitch_deg']-c['pitch'])<.001
            u,v=round(c['u']),round(c['v'])
            roi=frames[source-1,v-4:v+5,u-4:u+5]
            assert np.count_nonzero(np.all(roi==[0,0,255],axis=2))>=15
            assert (shot['status']=='hit')==(shot['id'] in accepted)
            evidence.append([shot['id'],title,source,release['frame'],(offset+source-1)/25,
                             (offset+release['frame']-1)/25,round(offset/25+shot['impact_at'],4),
                             round(c['u'],3),round(c['v'],3),round(c['lead'],4),round(c['hud_yaw'],5),
                             round(c['hud_pitch'],5),round(c['yaw'],5),round(c['pitch'],5),
                             round(shot['yaw_deg'],5),round(shot['pitch_deg'],5),shot['target'],
                             shot['status'],'有效命中' if shot['id'] in accepted else '未命中'])
        print(key,offset/25,len(rows),len(shots),len(accepted))
        offset+=len(rows)
        stages.append(raw)
    with (out/'红框直控-逐发核对.csv').open('w',encoding='utf-8-sig',newline='') as file:
        w=csv.writer(file)
        w.writerow('序号,阶段,阶段内红框帧,阶段内发球帧,红框视频时刻_s,发球视频时刻_s,碰撞视频时刻_s,红框中心u_px,红框中心v_px,提前量_s,程序Yaw_左正_deg,程序Pitch_上正_deg,云台Yaw指令_右正_deg,云台Pitch指令_deg,实发Yaw_右正_deg,实发Pitch_deg,接触部件,Unity首次碰撞,裁判判定'.split(','))
        w.writerows(evidence)
    print('MISS', [r for r in evidence if r[-1]=='未命中'])
    video=out/'机甲杯-红框直控-四阶段.mp4'
    cmd=['ffmpeg','-v','error','-n','-f','rawvideo','-pix_fmt','bgr24','-s','640x360','-framerate','25',
         '-i','pipe:0','-vf','scale=1280:720:flags=neighbor+full_chroma_int:out_color_matrix=bt709,format=yuv420p',
         '-colorspace','bt709','-color_trc','bt709','-color_primaries','bt709','-c:v','libx264','-crf','10',
         '-preset','fast','-movflags','+faststart',str(video)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as proc:
        for p in stages:
            with p.open('rb') as f:shutil.copyfileobj(f,proc.stdin)
        proc.stdin.close()
        assert proc.wait()==0
    print('Total frames',offset,'seconds',offset/25)

if __name__=='__main__':
    export(Path(sys.argv[1]),Path(sys.argv[2]) if len(sys.argv)>2 else Path(sys.argv[1]))
