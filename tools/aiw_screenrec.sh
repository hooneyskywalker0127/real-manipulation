#!/bin/bash
# Record the RViz window on this PC (X11) to an mp4. Stop with Ctrl+C.
# usage: bash tools/aiw_screenrec.sh [out.mp4]      (start RViz first: tools/aiw_rviz.sh)
OUT=${1:-/home/sehoon/aiw_nav_rviz_$(date +%y%m%d_%H%M).mp4}
W=$(xdotool search --name " - RViz$" | head -1)
[ -z "$W" ] && { echo "no RViz window"; exit 1; }
eval "$(xdotool getwindowgeometry --shell "$W")"     # X Y WIDTH HEIGHT
read SW SH < <(xdpyinfo | sed -n "s/.*dimensions: *\([0-9]*\)x\([0-9]*\).*/\1 \2/p")
[ $((X + WIDTH)) -gt "$SW" ] && WIDTH=$((SW - X))     # window partly off-screen: x11grab needs it inside
[ $((Y + HEIGHT)) -gt "$SH" ] && HEIGHT=$((SH - Y))
WIDTH=$((WIDTH / 2 * 2)); HEIGHT=$((HEIGHT / 2 * 2))   # x264 needs even sizes
echo "recording ${WIDTH}x${HEIGHT} at +$X,$Y -> $OUT"
exec ffmpeg -loglevel error -y -f x11grab -framerate 30 -video_size ${WIDTH}x${HEIGHT} -i ${DISPLAY:-:0}.0+$X,$Y \
  -c:v libx264 -preset veryfast -crf 23 -pix_fmt yuv420p "$OUT"
