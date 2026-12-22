#!/usr/bin/env bash
# 只借用本机已有、已关机的 spvision。Docker 不拉镜像、不联网、不映射设备。
set -eu
if [[ $# -gt 1 || ( $# -eq 1 && $1 != --safety ) ]]; then echo 'usage: lima.sh [--safety]' >&2; exit 2; fi
test -f .claude/skills/rm-vision-doctor/simulate.sh
status() { limactl list spvision --format '{{.Status}}' </dev/null; }
if [ "$(status)" != Stopped ]; then echo 'spvision 不存在或正在使用，未操作' >&2; exit 1; fi
start=$(mktemp)
cleanup() {
  rc=$?
  trap - EXIT
  rm -f "$start"
  limactl stop spvision </dev/null >&2 || echo '请核查停机状态' >&2
  state=$(status)
  echo "spvision: $state" >&2
  [ "$state" = Stopped ] || exit 99
  exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
if ! limactl start --tty=false --timeout=25s spvision </dev/null >"$start" 2>&1; then
  # 此 VM 的 rootless 探针可能超时，实际用已安装的系统 Docker。
  grep -q 'Guest agent is running' "$start" || { cat "$start" >&2; exit 2; }
fi
limactl shell --workdir / spvision docker run --rm --pull=never --network none \
  --mount "type=bind,src=$PWD,dst=/workspace,readonly" --workdir /workspace \
  --entrypoint /bin/bash sp_vision_build:22.04 -ec '
    bash docker/make-daheng-stub.sh
    export OpenVINO_DIR=/usr/lib/cmake/openvino2024.6.0
    bash .claude/skills/rm-vision-doctor/simulate.sh "$@"
  ' bash "$@" </dev/null 2>&1
