#!/usr/bin/env bash
# 맵 타이어 사진(결함 박스 라벨) 수집 -> YOLO 추가 학습 -> 시험을 한 번에 돈다. Isaac Sim이 깔린 PC에서(GUI 불필요, 헤드리스).
#   bash tire_anomaly/capture_pipeline.sh            # 빌드부터
#   SKIP_BUILD=1 bash tire_anomaly/capture_pipeline.sh
#   STAGE=train bash tire_anomaly/capture_pipeline.sh  # 촬영이 끝난 뒤 학습·시험만
# 로그: ~/tire_capture_pipeline.log, 촬영 진행: $CAP/{train,test}/capture.log, 결과: ~/<NAME>_eval.md(새 시험), ~/<NAME>_eval_old.md(이전 시험)
set -uo pipefail
REPO=$(cd "$(dirname "$0")/.." && pwd)
PY=${CN7_TRAIN_PY:-$HOME/anomaly_venv/bin/python}
RUNS=${CN7_YOLO_RUNS:-$HOME/yolo_runs}
SDG=${CN7_SDG_DATA:-$HOME/tire_sdg_run/output/run_v2}       # 없으면 SDG 없이 맵 촬영 데이터로만 추가 학습
BASE=${CN7_BASE_MODEL:-$REPO/tire_anomaly/models/yolo11n_mapcap2/weights/best.pt}
BG=$HOME/map_bg/images                                       # 맵 정상 사진(1~3번째 수집분), 라벨 없음
CAP=${CN7_CAP_DIR:-$HOME/map_cap_v2}                         # 이번 촬영(무작위 결함 덮기, capture_map --mode overlay)
OLD=${CN7_CAP_OLD:-$HOME/map_cap}                            # 이전 촬영(빌드에 구운 고정 모양 결함). 있으면 같이 학습·시험
NAME=${CN7_MODEL_NAME:-yolo11n_mapcap3}
LOG=$HOME/tire_capture_pipeline.log
say() { echo "[$(date +%T)] $*" | tee -a "$LOG"; }

if [ "${STAGE:-capture}" = "train" ]; then
  if [ ! -d "$BG" ] && [ -d "$HOME/map_tire_data/good" ]; then
    mkdir -p "$BG" && find "$HOME/map_tire_data/good" -name '*.png' ! -name '*_p4.png' -exec cp {} "$BG/" \;
  fi
  DATA=(); [ -d "$SDG/images/train" ] && DATA=(--data "$SDG")
  BGA=(); [ -d "$BG" ] && BGA=(--background "$BG")
  EX=(--extra "$CAP/train"); [ -d "$OLD/train/images" ] && EX+=(--extra "$OLD/train")
  say "학습 시작 (기준 $BASE, SDG ${DATA[*]:-없음}, 배경 ${BGA[*]:-없음}, ${EX[*]})"
  cd "$REPO" && "$PY" -B tire_anomaly/train_yolo.py "${DATA[@]}" --out "$RUNS" --model "$BASE" --epochs 40 \
      --batch 16 --name "$NAME" "${BGA[@]}" "${EX[@]}" >> "$LOG" 2>&1
  say "학습 끝 rc=$?"
  "$PY" -B tire_anomaly/eval_map.py --images "$CAP/test/images" \
      --model "$RUNS/$NAME/weights/best.pt" --model "$BASE" --out "$HOME/${NAME}_eval.md" >> "$LOG" 2>&1
  if [ -d "$OLD/test/images" ]; then
    "$PY" -B tire_anomaly/eval_map.py --images "$OLD/test/images" \
        --model "$RUNS/$NAME/weights/best.pt" --model "$BASE" --out "$HOME/${NAME}_eval_old.md" >> "$LOG" 2>&1
  fi
  say "PIPELINE DONE rc=$?"
  exit 0
fi

if [ -z "${SKIP_BUILD:-}" ]; then
  say "맵 빌드(모든 타이어 불량) 시작"
  (cd "$REPO" && env -i HOME="$HOME" PATH=/usr/bin:/bin bash wheel_cell/build.sh --random-rejects 1.0 --reject-seed 11) >> "$LOG" 2>&1
  rc=$?; say "빌드 끝 rc=$rc"; [ $rc -eq 0 ] || exit $rc
fi
rm -rf "$CAP"
ISAAC=${ISAAC_SIM_ROOT:-$HOME/isaacsim}
for set in "train 400 21 p9" "test 80 77 p8"; do
  read -r name n seed tag <<< "$set"
  for try in 1 2 3; do          # 렌더러가 죽으면 찍은 데서부터 이어 찍는다(타이어마다 시드 고정)
    say "촬영 $name 시작(헤드리스, 타이어 $n개, 시도 $try)"
    (cd "$REPO" && env -i HOME="$HOME" PATH=/usr/bin:/bin "$ISAAC/python.sh" -B tire_anomaly/capture_map.py \
        --scene scene/wheel_cell.usda --out "$CAP/$name" --tires "$n" --seed "$seed" --tag "$tag") \
        > "$HOME/tire_capture_$name.log" 2>&1
    rc=$?; say "촬영 $name 끝 rc=$rc $(tail -1 "$CAP/$name/capture.log" 2>/dev/null)"
    [ $rc -eq 0 ] && break
  done
  [ $rc -eq 0 ] || exit $rc
done
STAGE=train bash "$0"
