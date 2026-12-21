#!/usr/bin/env bash
# Render on the GPU box, detached, so it keeps going if this machine sleeps.
#
#   render/chimera.sh start    ship scripts and meshes, render the stills and the loop
#   render/chimera.sh status   last lines of the log
#   render/chimera.sh fetch    copy the results to render/out/ and encode the loop
set -euo pipefail
cd "$(dirname "$0")/.."
HOST="${CHIMERA_HOST:-chimera}"

case "${1:-status}" in
  start)
    ssh "$HOST" "if not exist goldfinch\\render\\out\\loop mkdir goldfinch\\render\\out\\loop"
    COPYFILE_DISABLE=1 tar czf - cad/design.py cad/build/links cad/stl/star.stl sim/delta.py render/*.py render/run.bat | ssh "$HOST" "cd goldfinch && tar xzf -"
    # Win32_Process.Create: the job belongs to Windows, not to this ssh session
    ssh "$HOST" "powershell -NoProfile -Command \"\$r = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{CommandLine='cmd /c %USERPROFILE%\\goldfinch\\render\\run.bat'; CurrentDirectory=\$env:USERPROFILE + '\\goldfinch'}; 'pid ' + \$r.ProcessId + ' rc ' + \$r.ReturnValue\"" ;;
  status)
    ssh "$HOST" "cd goldfinch/render/out && for %f in (half1 half2 stills) do @if exist %f.log powershell -NoProfile -Command \"Select-String -Path %f.log -Pattern 'frame|Error:|Saved' -ErrorAction SilentlyContinue | Select-Object -Last 1 | ForEach-Object Line\"" ;;
  fetch)
    mkdir -p render/out
    ssh "$HOST" "cd goldfinch/render/out && tar cf - *.png loop" | tar xf - -C render/out
    ffmpeg -loglevel error -y -framerate 24 -i render/out/loop/%04d.png -c:v libx264 -crf 20 -preset slow \
      -pix_fmt yuv420p -movflags +faststart render/out/loop.mp4 ;;
esac
