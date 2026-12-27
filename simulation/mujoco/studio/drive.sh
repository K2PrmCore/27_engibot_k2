#!/usr/bin/env bash
# Read local drives only. Never start a ROS controller or publish recorded input.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$here/../recordings"
analysis_args=()
if [[ "${1:-}" == --ridge ]]; then
    root="$root/ridge"
    analysis_args+=(--ridge)
    shift
fi
action="${1:-analyze}"
if (( $# )); then shift; fi
case "$action" in
    list|analyze|replay) ;;
    *) echo "用法：drive.sh [--ridge] list | analyze [文件] [--csv 路径] | replay [文件] [--start 秒] [--speed 倍速]" >&2; exit 2 ;;
esac
if [[ "$action" == list && $# -gt 0 ]]; then
    echo "list 不接受额外参数" >&2
    exit 2
fi
if (( $# )) && [[ "$1" != -* ]]; then
    file="$1"
    shift
    if [[ ! -f "$file" ]]; then file="$root/$file"; fi
    if [[ ! -f "$file" ]]; then echo "找不到驾驶记录 $file" >&2; exit 1; fi
else
    shopt -s nullglob
    files=("$root"/*.sqlite3)
    if (( ! ${#files[@]} )); then echo "还没有驾驶记录，请先运行 live.sh" >&2; exit 1; fi
    if [[ "$action" == list ]]; then
        printf '%s\n' "${files[@]##*/}"
        exit 0
    fi
    file="${files[-1]}"
fi
echo "驾驶记录 ${file##*/}"
if [[ "$action" == analyze ]]; then
    if [[ $# == 1 && "$1" == --csv ]]; then
        mkdir -p "$root"
        name="${file##*/}"
        set -- --csv "$root/${name%.*}-$(date +%H%M%S).csv"
        echo "逐帧数据 $2"
    fi
    exec python3 -B "$here/analyze.py" "$file" "${analysis_args[@]}" "$@"
fi
suspension="$(python3 -B "$here/preview_model.py" "$file")"
if [[ -n "$suspension" ]]; then
    source /opt/ros/humble/setup.bash
    source "$here/../../../install/local_setup.bash"
    python3 -B "$here/export_preview.py" --live --suspension "$suspension"
fi
exec python.exe -X utf8 -B "$(wslpath -w "$here/replay.py")" "$(wslpath -w "$(realpath "$file")")" "$@"
