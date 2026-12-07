#!/usr/bin/env bash
# Makes the camera recordings of a session watchable, and copies what is needed for watching to this PC:
#   1. on the lab host, makes view_<camera>.mp4 (H.264) next to each episode's camera recordings, all cameras and episodes
#      at once (at most 4 at a time, lowest priority, so other work on the lab host is not slowed); a view file that is
#      already there is kept,
#      A depth recording (cam_rs_depth.pngs: 16-bit distances, YAM_RECORD_CAMS=rs_depth) becomes two files:
#      depth_rs_depth.mkv, the same numbers exactly (FFV1, 16-bit grey, millimetres, 0 = nothing measured), and
#      view_rs_depth.mp4 for looking at (near dark, far bright, 2 m and beyond white, black = nothing measured);
#      rs_depth_camera.json in the session folder has the lens data that turns a pixel and its distance into a point,
#   2. copies the session to this PC WITHOUT the raw camera recordings (cam_*.mjpeg, about 0.7 MB/s per camera): the
#      view files, the depth files, steps, frame times and events. The raw recordings stay on the lab host (nothing there is deleted);
#      scripts/ops/episodes_fetch.sh <session> copies everything, raw recordings included.
# Usage: episodes_videos.sh <session name>
set -u
N=$1; P=$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd); . "$P/config/teleop_session.conf" || exit 2; DEST=$P/data/episodes
[ "${YAM_ROBOT:-yam}" = nero ] && { LAB_HOST=$NERO_LAB_HOST; LAB_DIR=${NERO_LAB_DIR:-nero-teleop}; }   # a NERO session: the NERO lab's PC
SSHO="ssh -o BatchMode=yes -o ControlMaster=no -o ControlPath=none -o ConnectTimeout=10"
. "$P/scripts/ops/local_mode.sh"; RSH=$SSHO; [ "$LOCAL" = 0 ] || RSH="$P/scripts/ops/local_rsh.sh"   # at the lab host itself: no SSH
t0=$SECONDS; rc=0
# shellcheck disable=SC2016
$SSHO "$LAB_HOST" bash -s -- "$LAB_DIR" "$N" <<'LAB' || { echo "some videos were not made on the lab host (above)"; rc=1; }
set -u
[ -x ~/"$1"/.venv-nero/bin/ffmpeg ] && PATH=~/"$1"/.venv-nero/bin:$PATH   # the NERO PC has no ffmpeg of its own (nero-setup)
cd ~/"$1/episodes/$2" || exit 2
one() {   # <episode dir>/cam_<camera>.mjpeg -> <episode dir>/view_<camera>.mp4 (written aside, then renamed)
  f=$1; e=$(dirname "$f"); c=$(basename "$f" .mjpeg); c=${c#cam_}; out=$e/view_$c.mp4; tmp=$e/.view_$c.mp4.part
  # The camera's own rate, from the episode's meta.json (frames received per second, rounded to a usual rate). Until
  # 2026-11-25 this was 30 for every camera: the RealSense through lab_rgbd.py (YAM_STEREO=depth) gives 15, so those
  # videos ran at double speed (a 5 min demo played in 2.5 min). A view made at another rate is made again.
  r=$(python3 -c 'import json,sys
try: f = json.load(open(sys.argv[1]))["cameras"][sys.argv[2]]["fps"]
except Exception: f = 30
print(min((5, 10, 15, 20, 25, 30, 60), key=lambda v: abs(v - f)))' "$e/meta.json" "$c" 2> /dev/null); r=${r:-30}
  [ -s "$out" ] && [ "$out" -nt "$f" ] && [ "$(ffprobe -v error -select_streams v:0 -show_entries stream=r_frame_rate -of csv=p=0 "$out")" = "$r/1" ] && { echo "$out: already made"; return 0; }
  nice -n 19 ffmpeg -nostdin -loglevel error -y -f mjpeg -framerate "$r" -i "$f" -c:v libx264 -crf 20 -pix_fmt yuv420p -threads 4 -f mp4 "$tmp" \
    && mv -f "$tmp" "$out" \
    && echo "$out: $(ffprobe -v error -count_frames -select_streams v:0 -show_entries stream=nb_read_frames,width,height -of csv=p=0 "$out") (width,height,frames), $(du -h "$out" | cut -f1)" \
    || { rm -f "$tmp"; echo "$out: FAILED"; return 1; }
}
depth() {   # <episode dir>/cam_<camera>.pngs -> depth_<camera>.mkv (the same numbers) and view_<camera>.mp4 (to look at)
  f=$1; e=$(dirname "$f"); c=$(basename "$f" .pngs); c=${c#cam_}; out=$e/depth_$c.mkv; view=$e/view_$c.mp4
  r=$(python3 -c 'import json,sys
try: f = json.load(open(sys.argv[1]))["cameras"][sys.argv[2]]["fps"]
except Exception: f = 30
print(min((5, 10, 15, 20, 25, 30, 60), key=lambda v: abs(v - f)))' "$e/meta.json" "$c" 2> /dev/null); r=${r:-30}
  [ -s "$out" ] && [ "$out" -nt "$f" ] && [ -s "$view" ] && [ "$view" -nt "$f" ] && { echo "$out: already made"; return 0; }
  nice -n 19 ffmpeg -nostdin -loglevel error -y -f image2pipe -c:v png -framerate "$r" -i "$f" \
      -map 0:v -c:v ffv1 -level 3 -pix_fmt gray16le -threads 4 -f matroska "$e/.depth_$c.mkv.part" \
      -map 0:v -vf "format=gray16le,lut=y='clip(val*32.7,0,65535)',format=yuv420p" -c:v libx264 -crf 20 -threads 4 -f mp4 "$e/.view_$c.mp4.part" \
    && mv -f "$e/.depth_$c.mkv.part" "$out" && mv -f "$e/.view_$c.mp4.part" "$view" \
    && echo "$out: $(ffprobe -v error -count_frames -select_streams v:0 -show_entries stream=nb_read_frames,width,height,pix_fmt -of csv=p=0 "$out") (width,height,format,frames), $(du -h "$out" | cut -f1)" \
    || { rm -f "$e/.depth_$c.mkv.part" "$e/.view_$c.mp4.part"; echo "$out: FAILED"; return 1; }
}
export -f one depth
# Any recording at all: ls fails when one of its names matches nothing, so each kind is asked on its own (until
# 2026-12-07 both were asked in one ls: a session with pictures but no depth, as every NERO session, made no videos)
{ ls episode_[0-9][0-9][0-9][0-9]/cam_*.mjpeg || ls episode_[0-9][0-9][0-9][0-9]/cam_*.pngs; } > /dev/null 2>&1 || { echo "no camera recordings in $PWD"; exit 0; }
rc=0
if ls episode_[0-9][0-9][0-9][0-9]/cam_*.mjpeg > /dev/null 2>&1; then
  printf '%s\0' episode_[0-9][0-9][0-9][0-9]/cam_*.mjpeg | xargs -0 -n 1 -P 4 bash -c 'one "$1"' _ || rc=1
fi
if ls episode_[0-9][0-9][0-9][0-9]/cam_*.pngs > /dev/null 2>&1; then
  printf '%s\0' episode_[0-9][0-9][0-9][0-9]/cam_*.pngs | xargs -0 -n 1 -P 4 bash -c 'depth "$1"' _ || rc=1
  # the lens of the depth picture, from the program that read the camera (it keeps it after the camera is let go)
  [ -s rs_depth_camera.json ] || python3 -c 'import json, sys, urllib.request
i = json.load(urllib.request.urlopen("http://127.0.0.1:28098/stats", timeout=3))["rs_depth"]["info"]
json.dump(i, open("rs_depth_camera.json", "w"), indent=1)' 2> /dev/null || echo "rs_depth_camera.json (the depth picture's lens data) was not written: scripts/lab_rgbd.py on port 28098 does not answer"
fi
exit $rc
LAB
echo "videos made on the lab host in $((SECONDS - t0)) s"; t1=$SECONDS
mkdir -p "$DEST" && rsync -a -z --partial --exclude='cam_*.mjpeg' --exclude='cam_*.pngs' --exclude='.view_*.part' --exclude='.depth_*.part' -e "$RSH" "$LAB_HOST:$LAB_DIR/episodes/$N" "$DEST/" \
  || { echo "copying the session failed"; exit 2; }
echo "copied to this PC in $((SECONDS - t1)) s (without the raw camera recordings): $(du -sh "$DEST/$N" | cut -f1)"
# VIDEO_FAST (settings; e.g. 2): also a speeded-up copy of every view on THIS PC, view_<camera>_x2.mp4, for showing
# a demo quickly. The view files themselves stay at the true speed (until 2026-11-25 a mistake made them play at
# double speed; the operator liked those for watching).
case "${VIDEO_FAST:-}" in ""|1) ;; 2|3|4)
  if command -v ffmpeg > /dev/null; then
    for v in "$DEST/$N"/episode_*/view_*.mp4; do
      case "$v" in *_x[0-9].mp4) continue;; esac
      [ -s "$v" ] || continue; o=${v%.mp4}_x$VIDEO_FAST.mp4
      [ -s "$o" ] && [ "$o" -nt "$v" ] && continue
      ffmpeg -nostdin -loglevel error -y -i "$v" -an -filter:v "setpts=PTS/$VIDEO_FAST" -r 30 -c:v libx264 -crf 20 -pix_fmt yuv420p "$o.part.mp4" && mv -f "$o.part.mp4" "$o" || { rm -f "$o.part.mp4"; echo "$o: not made"; }
    done
    echo "speeded-up copies (x$VIDEO_FAST): $DEST/$N/episode_*/view_*_x$VIDEO_FAST.mp4"
  else echo "VIDEO_FAST is set but ffmpeg is not installed on this PC: no speeded-up copies"; fi;;
  *) echo "VIDEO_FAST must be 2, 3 or 4 (or empty): no speeded-up copies";;
esac
echo "raw camera recordings stay on the lab host: ~/$LAB_DIR/episodes/$N/episode_*/cam_*.mjpeg (scripts/ops/episodes_fetch.sh $N copies them)"
exit $rc
