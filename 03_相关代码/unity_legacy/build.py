"""Compile the local copy of autoaim_learn.cpp with the original YOLO headers and runtime."""
from paths import ROOT, project, MODEL
import shutil, subprocess
src=project()
for lib in (src/'output').glob('onnx*.dll'):
    if not (ROOT/lib.name).exists():
        shutil.copy2(lib, ROOT/lib.name)
shutil.copy2(src/'classes.txt',ROOT/'classes.txt')
flags=['g++','-std=c++17','-O2','-DROBOMINI_SIM_ONLY','-I..','-I../include','-isystem'+(src/'include').as_posix(),
       '-isystemC:/msys64/ucrt64/include/opencv5','-isystemC:/msys64/ucrt64/include/onnxruntime',
       '../autoaim_learn.cpp','-o','autoaim_learn.exe']
flags+=['-l'+x for x in 'onnxruntime opencv_objdetect opencv_calib opencv_highgui opencv_videoio opencv_imgcodecs opencv_imgproc opencv_features opencv_flann opencv_geometry opencv_core'.split()]
subprocess.run(flags,cwd=ROOT,check=True)

