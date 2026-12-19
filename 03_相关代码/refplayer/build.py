from pathlib import Path
import os, subprocess
here=Path(__file__).resolve().parent
sdk=Path(os.environ.get("UNITY_DOTNET_SDK", "path/to/Unity/Editor/Data/DotNetSdk"))
managed=here/'Player/ROBOMINI2027_Data/Managed'
args=[sdk/'dotnet.exe',sdk/'sdk/8.0.318/Roslyn/bincore/csc.dll','-nologo','-noconfig','-target:library','-nostdlib+','-optimize+','-out:'+str(managed/'Assembly-CSharp.dll')]
args += ['-r:'+str(p) for p in managed.glob('*.dll') if p.name!='Assembly-CSharp.dll']
args += sorted((here/'src').glob('*.cs'))
subprocess.run(args,cwd=here,check=True)
