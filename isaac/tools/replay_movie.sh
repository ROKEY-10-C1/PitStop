#!/usr/bin/env bash
# 녹화(npz)를 한 번에 이어지는 카메라(isaac/movie.py SHOTS)로 실제 속도(30 fps) mp4로 만든다.
#   isaac/tools/replay_movie.sh docs/replay/20261203-213625.npz [out.mp4]
#   CN7_MOVIE_STRIDE=30 isaac/tools/replay_movie.sh ...   # 미리보기: 30프레임마다 한 장(카메라 구도 확인용)
# Isaac GUI 창(1920×1080)을 띄워 화면 전체(3D 뷰 + 켜진 센서 창)를 저장한다. 물리는 돌리지 않는다.
set -eo pipefail
SRC=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
NPZ=$(realpath "$1"); OUT=$(realpath -m "${2:-${NPZ%.npz}.mp4}")
FRAMES="${OUT%.mp4}_frames"; rm -rf "$FRAMES"; mkdir -p "$FRAMES"
LOG="${OUT%.mp4}.log"
STRIDE="${CN7_MOVIE_STRIDE:-1}"
echo "녹화: $NPZ → $OUT (프레임 $FRAMES, 로그 $LOG)"
CN7_MOVIE_DIR="$FRAMES" CN7_MOVIE_STRIDE="$STRIDE" CN7_MOVIE_RANGE="${CN7_MOVIE_RANGE:-}" CN7_ROS_DOMAIN="${CN7_ROS_DOMAIN:-197}" \
    "$SRC/isaac/run.sh" --build --gui --play --replay-file "$NPZ" > "$LOG" 2>&1 || true
grep -q "MOVIE done" "$LOG" || { echo "영상 프레임 저장 실패: $LOG"; tail -20 "$LOG"; exit 1; }
FPS=$(python3 -c "print(30/$STRIDE if $STRIDE>1 else 30)")
env -u PYTHONPATH -u PYTHONHOME -u LD_LIBRARY_PATH /usr/bin/python3 - "$FRAMES" "$OUT" "$FPS" <<'PY'
import cv2, glob, json, os, sys
files = sorted(glob.glob(sys.argv[1] + "/[0-9]*.png"))
first = cv2.imread(files[0]); h, w = first.shape[:2]
overlay, cache = {}, {}
if os.path.exists(sys.argv[1] + "/overlay.jsonl"):      # 판별 창 그림(isaac/movie.py _tire_overlay)
    for line in open(sys.argv[1] + "/overlay.jsonl"):
        o = json.loads(line); overlay[o["frame"]] = o["items"]
out = cv2.VideoWriter(sys.argv[2], cv2.VideoWriter_fourcc(*"avc1"), float(sys.argv[3]), (w, h))
for k, f in enumerate(files):
    img = cv2.imread(f)
    if img is None or img.shape[:2] != (h, w):
        continue
    for it in overlay.get(k, ()):
        src = cache.setdefault(it["img"], cv2.imread(it["img"]))
        x, y, rw, rh = (int(round(v)) for v in it["rect"])
        s = min(rw / src.shape[1], rh / src.shape[0])          # 비율 유지, 가운데
        pw, ph = int(src.shape[1] * s), int(src.shape[0] * s)
        px, py = x + (rw - pw) // 2, y + (rh - ph) // 2
        if px >= 0 and py >= 0 and px + pw <= w and py + ph <= h:
            img[py:py + ph, px:px + pw] = cv2.resize(src, (pw, ph), interpolation=cv2.INTER_AREA)
    out.write(img)
out.release()
print("mp4 %s: %d frames %dx%d %.0f fps" % (sys.argv[2], len(files), w, h, float(sys.argv[3])))
PY
