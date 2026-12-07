#!/bin/bash
# work/<name>.ply (tools/cloud_to_splat.py) -> work/<name>_nurec.usdz with NVIDIA 3DGRUT's transcode (NuRec USDZ, what
# Isaac Sim 5.1 renders). Runs in ~/Projects/3dgrut/.venv_export (torch CPU + 3DGRUT's pyproject deps).
#   bash tools/make_splat_usdz.sh [name]        (default warehouse_splat)
set -e
R=$HOME/Documents/GitHub/real-manipulation; N=${1:-warehouse_splat}
cd $HOME/Projects/3dgrut
PYTHONPATH=. .venv_export/bin/python -m threedgrut.export.scripts.transcode $R/work/$N.ply -o $R/work/${N}_nurec.usdz --format nurec
ls -la $R/work/${N}_nurec.usdz && echo 변환완료
