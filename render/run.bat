@echo off
rem two loop halves side by side: a single one leaves the GPU idle while the CPU prepares each frame
cd /d %USERPROFILE%\goldfinch
set B="C:\Program Files\Blender Foundation\Blender 5.1\blender.exe" -b --factory-startup -P render\scene.py -- --gpu
set O=render\out
start "" /b cmd /c "%B% --shot loop --samples 48 --frames 141-281 --out %O%\loop > %O%\half2.log 2>&1"
%B% --shot loop --samples 48 --frames 0-140 --out %O%\loop > %O%\half1.log 2>&1
%B% --shot hero --samples 256 --out %O%\hero.png > %O%\stills.log 2>&1
%B% --shot exploded --samples 256 --out %O%\exploded.png >> %O%\stills.log 2>&1
%B% --shot closeup --samples 256 --out %O%\closeup.png >> %O%\stills.log 2>&1
%B% --shot flat --samples 128 --out %O%\flat.png >> %O%\stills.log 2>&1
