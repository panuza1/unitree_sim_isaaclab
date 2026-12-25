#!/usr/bin/env bash
set -u
for envname in env_isaaclab g1_sdk go2_stairs tv unitree_rl_mjlab unt_sim; do
  py="/home/admin/miniconda3/envs/${envname}/bin/python"
  [ -x "$py" ] || continue
  "$py" - <<'PY'
import sys
try:
 import pinocchio
 version=getattr(pinocchio,'__version__','unknown')
 try:
  import pinocchio.casadi
  state='PASS'
 except Exception as exc:
  state=f'FAIL {type(exc).__name__}: {exc}'
 print(f'ENV_CHECK python={sys.prefix} pinocchio={version} pinocchio.casadi={state}')
except Exception as exc:
 print(f'ENV_CHECK python={sys.prefix} pinocchio=ABSENT {type(exc).__name__}: {exc}')
PY
done
