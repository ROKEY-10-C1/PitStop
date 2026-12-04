#!/usr/bin/env bash
# 맵 타이어 사진(결함 박스 라벨) 수집 -> YOLO 추가 학습 -> 시험을 한 번에 돈다. Isaac Sim이 깔린 PC에서(GUI 불필요, 헤드리스).
#   bash isaac/tire_station/capture_pipeline.sh            # 빌드부터
#   SKIP_BUILD=1 bash isaac/tire_station/capture_pipeline.sh
#   STAGE=train bash isaac/tire_station/capture_pipeline.sh  # 촬영이 끝난 뒤 학습·시험만
#   CN7_MODELS="yolo11n.pt yolo11s.pt" CN7_REAL_BG=~/real_bg/images SKIP_BUILD=1 bash isaac/tire_station/capture_pipeline.sh
#       # 3차(2026-12-01): 실사 오검출 대응 무늬로 새로 찍고, 11n·11s를 사전학습에서 같은 데이터로 학습해 비교
# 로그: ~/tire_capture_pipeline.log, 촬영 진행: $CAP/{train,test}/capture.log, 결과: ~/<TAG>_eval_<촬영 폴더>.md
# 촬영은 CAP 폴더를 지우고 다시 찍는다. 이전 촬영 CN7_CAP_PREV(기본 map_cap_v2)는 학습·시험, CN7_CAP_OLD(map_cap)는 시험에만 쓴다.
set -uo pipefail
REPO=$(cd "$(dirname "$0")/../.." && pwd)
PY=${CN7_TRAIN_PY:-$REPO/venvs/judge/bin/python}   # 판별 venv(torch·ultralytics, bash setup.sh judge)
RUNS=${CN7_YOLO_RUNS:-$HOME/yolo_runs}
SDG=${CN7_SDG_DATA:-$HOME/tire_sdg_run/output/run_v2}       # 없으면 SDG 없이 맵 촬영 데이터로만 추가 학습
BASE=${CN7_BASE_MODEL:-$REPO/services/vision/tire_judge/models/yolo11s_mapcap3/weights/best.pt}
BG=$HOME/map_bg/images                                       # 맵 정상 사진(1~3번째 수집분), 라벨 없음
CAP=${CN7_CAP_DIR:-$HOME/map_cap_v3}                         # 이번 촬영(무작위 결함 덮기 + 실사 대응 무늬)
OLD=${CN7_CAP_OLD:-$HOME/map_cap}                            # 1차 촬영(빌드에 구운 고정 모양 결함). 시험에만 쓴다
NAME=${CN7_MODEL_NAME:-yolo11n_mapcap3}
# 여러 모델을 사전학습 가중치에서 같은 데이터로 따로 학습해 비교(예: "yolo11n.pt yolo11s.pt"). 이름은 <모델>_<TAG>.
# 비우면 예전처럼 BASE에서 이어 학습해 NAME 하나를 만든다.
MODELS=${CN7_MODELS:-}
TAG=${CN7_DATA_TAG:-mapcap3}
PREV=${CN7_CAP_PREV-$HOME/map_cap_v2}                                     # 이전 촬영 폴더들(공백 구분): train은 학습, test는 시험에 더함
REAL_BG=${CN7_REAL_BG:-}                                     # 실사 정상 바퀴 사진 PNG 폴더(라벨 없음, 학습에만)
EPOCHS=${CN7_EPOCHS:-40}
LOG=$HOME/tire_capture_pipeline.log
say() { echo "[$(date +%T)] $*" | tee -a "$LOG"; }

if [ "${STAGE:-capture}" = "train" ]; then
  if [ ! -d "$BG" ] && [ -d "$HOME/map_tire_data/good" ]; then
    mkdir -p "$BG" && find "$HOME/map_tire_data/good" -name '*.png' ! -name '*_p4.png' -exec cp {} "$BG/" \;
  fi
  DATA=(); [ -d "$SDG/images/train" ] && DATA=(--data "$SDG")
  BGA=(); [ -d "$BG" ] && BGA=(--background "$BG")
  [ -n "$REAL_BG" ] && [ -d "$REAL_BG" ] && BGA+=(--background "$REAL_BG")
  EX=(--extra "$CAP/train"); TESTS=("$CAP")
  for d in $PREV; do
    [ -d "$d/train/images" ] && EX+=(--extra "$d/train")
    [ -d "$d/test/images" ] && TESTS+=("$d")
  done
  # 1차 촬영(종류마다 결함 모양 하나)은 모양을 외우게 해서 학습에서 뺀다(2026-12-01). 시험셋은 이전 성능 비교용으로 남긴다.
  [ -d "$OLD/test/images" ] && TESTS+=("$OLD")
  if [ -n "$MODELS" ]; then
    RUNS_LIST=(); for m in $MODELS; do RUNS_LIST+=("$m:$(basename "$m" .pt)_$TAG"); done
    CMP=()
  else
    RUNS_LIST=("$BASE:$NAME"); CMP=(--model "$BASE")
  fi
  MS=()
  for item in "${RUNS_LIST[@]}"; do
    m=${item%%:*}; n=${item#*:}
    say "학습 시작 $n (기준 $m, SDG ${DATA[*]:-없음}, 배경 ${BGA[*]:-없음}, ${EX[*]})"; t0=$(date +%s)
    (cd "$REPO" && "$PY" -B services/vision/tire_judge/train_yolo.py "${DATA[@]}" --out "$RUNS" --model "$m" --epochs "$EPOCHS" \
        --batch 16 --name "$n" "${BGA[@]}" "${EX[@]}") >> "$LOG" 2>&1
    say "학습 끝 $n rc=$? $(( $(date +%s) - t0 ))s"
    MS+=(--model "$RUNS/$n/weights/best.pt")
  done
  for d in "${TESTS[@]}"; do
    (cd "$REPO" && "$PY" -B services/vision/tire_judge/eval_map.py --images "$d/test/images" "${MS[@]}" "${CMP[@]}" \
        --out "$HOME/${TAG}_eval_$(basename "$d").md") >> "$LOG" 2>&1
  done
  say "PIPELINE DONE rc=$?"
  exit 0
fi

if [ -z "${SKIP_BUILD:-}" ]; then
  say "맵 빌드(모든 타이어 불량) 시작"
  (cd "$REPO" && env -i HOME="$HOME" PATH=/usr/bin:/bin bash isaac/scene_build/build.sh --random-rejects 1.0 --reject-seed 11) >> "$LOG" 2>&1
  rc=$?; say "빌드 끝 rc=$rc"; [ $rc -eq 0 ] || exit $rc
fi
rm -rf "$CAP"
ISAAC=${ISAAC_SIM:-${ISAAC_SIM_ROOT:-$HOME/isaacsim}}
for set in "train 400 21 p9" "test 80 77 p8"; do
  read -r name n seed tag <<< "$set"
  for try in 1 2 3; do          # 렌더러가 죽으면 찍은 데서부터 이어 찍는다(타이어마다 시드 고정)
    say "촬영 $name 시작(헤드리스, 타이어 $n개, 시도 $try)"
    (cd "$REPO" && env -i HOME="$HOME" PATH=/usr/bin:/bin "$ISAAC/python.sh" -B isaac/tire_station/capture_map.py \
        --scene isaac/scene/wheel_cell.usda --out "$CAP/$name" --tires "$n" --seed "$seed" --tag "$tag") \
        > "$HOME/tire_capture_$name.log" 2>&1
    rc=$?; say "촬영 $name 끝 rc=$rc $(tail -1 "$CAP/$name/capture.log" 2>/dev/null)"
    [ $rc -eq 0 ] && break
  done
  [ $rc -eq 0 ] || exit $rc
done
STAGE=train bash "$0"
