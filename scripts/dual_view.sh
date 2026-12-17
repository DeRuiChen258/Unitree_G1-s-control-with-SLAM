#!/usr/bin/env bash
set -euo pipefail
probe() {
    ffprobe -v error -select_streams v:0 -count_frames -show_entries stream=nb_read_frames,avg_frame_rate,duration,start_time -of csv=p=0 "$1"
}
for dir in "$@"; do
    body=$(probe "$dir/body.mp4")
    ego=$(probe "$dir/ego.mp4")
    [[ -n "$body" && "$body" == "$ego" ]] || { echo "Unmatched streams in $dir" >&2; exit 1; }
    ffmpeg -nostdin -v error -xerror -y -i "$dir/body.mp4" -i "$dir/ego.mp4" \
        -filter_complex '[1:v]scale=720:540:flags=lanczos,setsar=1[right];[0:v][right]hstack=inputs=2[v]' \
        -map '[v]' -an -c:v libx264 -preset veryfast -crf 17 -pix_fmt yuv420p -movflags +faststart "$dir/dual_view.mp4"
    [[ $(probe "$dir/dual_view.mp4") == "$body" ]]
    echo "$dir $body"
done
