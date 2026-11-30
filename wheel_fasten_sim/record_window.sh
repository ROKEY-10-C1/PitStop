#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 || $# -gt 2 || $1 != *.webm ]]; then
    echo "사용법: bash $0 출력.webm [Isaac-Sim-창-XID]" >&2
    exit 2
fi
if [[ -z ${DISPLAY:-} ]]; then
    echo "X11 데스크톱에서 실행하세요." >&2
    exit 2
fi
for tool in xwininfo gst-launch-1.0; do
    if ! command -v "$tool" >/dev/null; then
        echo "필요한 프로그램: $tool" >&2
        exit 2
    fi
done

output=$1
if [[ $# -eq 2 ]]; then
    window=$(LC_ALL=C xwininfo -id "$2")
else
    echo "녹화할 Isaac Sim 창을 클릭하세요."
    window=$(LC_ALL=C xwininfo)
fi
if [[ ! $window =~ Window\ id:\ (0x[[:xdigit:]]+)\ \"Isaac\ Sim ]]; then
    echo "Isaac Sim 창을 찾지 못했습니다." >&2
    exit 2
fi
xid=${BASH_REMATCH[1]}
if ! (set -o noclobber; : > "$output"); then
    echo "녹화 파일을 만들 수 없습니다: $output" >&2
    exit 2
fi

echo "녹화 중. Ctrl+C를 눌러 WebM 파일을 저장합니다."
exec gst-launch-1.0 -q -e \
    ximagesrc "xid=$xid" use-damage=false show-pointer=false \
    ! video/x-raw,framerate=30/1 ! videoconvert \
    ! vp8enc deadline=1 cpu-used=8 threads=4 ! webmmux \
    ! filesink "location=$output"
