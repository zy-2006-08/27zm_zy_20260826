#!/bin/bash
# Flash 只读。SWD 会接管调试端口；不是无影响操作，必须先确认断能和探针身份。
set -euo pipefail
umask 077
[[ $# == 3 && $3 == --isolated-read-approved && $2 =~ ^[a-zA-Z0-9_-]+$ ]] || exit 2
case "$1" in
  cmsis-dap|jlink) transport=swd ;;
  stlink) transport=dapdirect_swd ;;
  *) echo '不支持的探针'; exit 2 ;;
esac
dir=$(mktemp -d "${TMPDIR:-/tmp}/rm-swd.XXXXXXXX")
echo "Mac 本地目录: $dir"
cd "$dir"
openocd -c 'gdb port disabled; tcl port disabled; telnet port disabled' \
  -f "interface/$1.cfg" -c "adapter serial $2; transport select $transport" \
  -f target/stm32f4x.cfg -c 'adapter speed 1000; init
    if {([mrw 0xE0042000] & 0xfff) != 0x413 || [mrh 0x1FFF7A22] != 1024} {error "unexpected chip or flash size"}
    mdw 0x1FFF7A10 3
    dump_image board.bin 0x08000000 0x100000
    dump_image confirm.bin 0x08000000 0x100000
    shutdown' > readback.log 2>&1
[[ $(wc -c < board.bin) == 1048576 ]]
cmp board.bin confirm.bin
rm confirm.bin
shasum -a 256 board.bin
