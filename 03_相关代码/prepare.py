"""Build the local training player and C++ program in the extracted folder."""

import shutil
import subprocess
import sys

from paths import MODEL, PLAYER, ROOT, project


def check_dependencies():
    source = project().resolve()
    if ROOT.is_relative_to(PLAYER.resolve()) or ROOT == source:
        raise SystemExit("请解压到原工程和原播放器之外的独立目录。")
    required = [
        MODEL,
        PLAYER / "ROBOMINI2027.exe",
        PLAYER / "ROBOMINI2027_Data/Managed/Assembly-CSharp.dll",
        source / "autoaim_learn.cpp",
        source / "classes.txt",
        source / "include/robomini/config.hpp",
        source / "include/robomini/pose.hpp",
        source / "include/yolos/yolos.hpp",
        source / "output/onnxruntime.dll",
    ]
    missing = [str(p) for p in required if not p.is_file()]
    if missing:
        raise SystemExit("以下本机依赖缺失，请检查 paths.py\n" + "\n".join(missing))
    if not shutil.which("g++"):
        raise SystemExit("未找到 g++，请将 C:/msys64/ucrt64/bin 加入 PATH。")
    try:
        import cv2
        import numpy
        from robomini_sim.rune_state_machine import RuneStateMachine
        from robomini_sim.geometry import base_angles_rad
        from refplayer.bridge import Sim
    except ImportError as error:
        raise SystemExit(f"无法加载复跑依赖，请检查 Python 环境与解压目录。\n{error}")


def main():
    check_dependencies()
    local = ROOT / "refplayer/Player"
    marker = local / ".isolated-training-copy"
    if local.exists():
        if local.resolve() != local or not marker.is_file() or local.samefile(PLAYER):
            raise SystemExit("refplayer/Player 已有其他文件，请改在新目录解压。")
    else:
        shutil.copytree(PLAYER, local)
        marker.touch()
    print("正在编译独立的 Unity 训练场和视觉程序……", flush=True)
    for script in ("refplayer/build.py", "build.py"):
        subprocess.run([sys.executable, "-X", "utf8", script], cwd=ROOT, check=True)
    print("编译完成。")


if __name__ == "__main__":
    main()
