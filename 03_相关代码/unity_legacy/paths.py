"""Local resource paths configuration. Override via environment variables or edit directly."""

import os
from pathlib import Path

ROOT = Path(__file__).resolve().parent

# 按本机实际位置配置，或通过环境变量传入
PLAYER = Path(os.environ.get("ROBOMINI_PLAYER", str(ROOT / "CapturePlayer")))
MODEL = Path(os.environ.get("ROBOMINI_MODEL", str(ROOT / "models/best.onnx")))
PROJECT = Path(os.environ["ROBOMINI_PROJECT"]) if os.environ.get("ROBOMINI_PROJECT") else None


def project():
    if PROJECT is not None:
        return PROJECT
    # 默认优先使用当前目录；如需引用外部原工程的 yolos 头文件与 onnxruntime.dll，请设置 ROBOMINI_PROJECT
    if (ROOT / "include/yolos/yolos.hpp").is_file():
        return ROOT
    raise SystemExit(
        "请设置环境变量 ROBOMINI_PROJECT 或在 paths.py 中将 PROJECT 指向包含 include/yolos 与 output/onnxruntime.dll 的工程目录。"
    )
