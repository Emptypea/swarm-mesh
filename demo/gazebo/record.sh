#!/bin/bash
# Rebuilds the 3D video: world -> Gazebo flight -> mesh run -> docs/swarm-3d.mp4 and .gif
# Needs Gazebo Harmonic with its Python bindings (gz-transport13, gz-msgs10), Python with
# numpy and Pillow, cmake, node with Playwright, ffmpeg. No GPU needed; without one the
# flight takes 10-15 minutes and about 1.5 GB of disk in build/.
#   micromamba create -n gz -c conda-forge gz-sim8 gz-transport13-python gz-msgs10-python python=3.12 numpy pillow
set -e
cd "$(dirname "$0")/../.."
FFMPEG=${FFMPEG:-ffmpeg}
OUT=$PWD/build/gazebo
cmake -B build > /dev/null
cmake --build build --target gazebo_trace
mkdir -p "$OUT"
cd demo/gazebo
python make_world.py "$OUT/world"

# Gazebo occasionally crashes while starting (a race in its discovery thread), so retry.
for try in 1 2 3 4; do
  rm -rf "$OUT/rec" && mkdir "$OUT/rec"
  gz sim -s -r --headless-rendering "$OUT/world/world.sdf" > "$OUT/gazebo.log" 2>&1 &
  server=$!
  status=0; python fly.py "$OUT/rec" || status=$?
  pkill -P $server 2> /dev/null || true
  kill $server 2> /dev/null || true
  wait $server 2> /dev/null || true
  [ $status = 0 ] && break
  [ $try = 4 ] && exit 1
done

read -r FAILS FAIL_AT END < <(python -c 'import scenario as s; print(s.FAILS, s.FAIL_AT, s.END)')
# Both relays are about equally good. Take the first radio seed for which the relay that
# fails is the one in use; the result of the failover plays no part in the choice.
for seed in $(seq 1 40); do
  status=0
  ../../build/gazebo_trace "$OUT/rec" "$OUT/world/buildings.txt" $FAILS $FAIL_AT $END $seed > "$OUT/trace.js" || status=$?
  [ $status = 3 ] || break
done
[ $status = 0 ]
rm -rf "$OUT/frames"
node film.js "$OUT/rec" "$OUT/world" "$OUT/trace.js" "$OUT/frames"
cd ../..
$FFMPEG -y -loglevel error -framerate 30 -i "$OUT/frames/%05d.jpg" -c:v libx264 -preset slow -crf 23 -pix_fmt yuv420p -movflags +faststart docs/swarm-3d.mp4
# The GIF is the part around the failure.
$FFMPEG -y -loglevel error -ss 17.5 -t 9.5 -i docs/swarm-3d.mp4 -vf "fps=10,scale=800:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle" docs/swarm-3d.gif
ls -la docs/swarm-3d.*
