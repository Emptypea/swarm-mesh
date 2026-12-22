#!/bin/sh
# Rebuilds docs/demo.mp4 and docs/demo.gif from a fresh simulator run.
# Needs cmake, node with Playwright, and ffmpeg (override with FFMPEG=/path/to/ffmpeg).
set -e
cd "$(dirname "$0")/.."
FFMPEG=${FFMPEG:-ffmpeg}
OUT=build/demo
cmake -B build > /dev/null
cmake --build build --target trace
mkdir -p $OUT
rm -f $OUT/frames/*.png
./build/trace > $OUT/trace.js
cp demo/replay.html $OUT/
node demo/record.js $OUT $OUT/frames
$FFMPEG -y -loglevel error -framerate 30 -i $OUT/frames/%05d.png -c:v libx264 -crf 20 -pix_fmt yuv420p -movflags +faststart docs/demo.mp4
$FFMPEG -y -loglevel error -framerate 30 -i $OUT/frames/%05d.png \
  -vf "fps=12,scale=960:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=96[p];[b][p]paletteuse=dither=none:diff_mode=rectangle" docs/demo.gif
ls -la docs/demo.mp4 docs/demo.gif
