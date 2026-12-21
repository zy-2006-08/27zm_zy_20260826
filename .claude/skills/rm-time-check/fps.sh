#!/usr/bin/env bash
set -euo pipefail
if [[ $# -lt 2 || $# -gt 3 || ! $1 =~ ^[a-zA-Z0-9][a-zA-Z0-9._-]*$ || ! $2 =~ ^[a-zA-Z0-9][a-zA-Z0-9._-]*$ || ! ${3:-} =~ ^(--sweep)?$ ]]; then
  echo '用法：bash fps.sh 已确认的SSH别名 相机完整SN [--sweep]' >&2
  exit 2
fi
ssh -T -oBatchMode=yes -oStrictHostKeyChecking=yes -oClearAllForwardings=yes -oConnectTimeout=8 \
    -oServerAliveInterval=5 -oServerAliveCountMax=2 "$1" "
  set -eu
  test \"\$(uname -m)\" = aarch64
  unset DISPLAY WAYLAND_DISPLAY
  export MVCAM_SDK_PATH=/opt/MVS MVCAM_COMMON_RUNENV=/opt/MVS/lib MVCAM_GENICAM_CLPROTOCOL=/opt/MVS/lib/CLProtocol ALLUSERSPROFILE=/opt/MVS/MVFG
  export LD_LIBRARY_PATH=/opt/MVS/lib/aarch64 PYTHONPATH=/opt/MVS/Samples/aarch64/Python/MvImport
  cd /opt/MVS
  exec timeout -k 10s 75s python3 -B -u - --sn '$2' ${3:-}
" < "$(dirname "$0")/fps.py"
