# 장착 로봇 팔 게인 튜닝 시험 (`wheel_mount_sim/gain_tune/`)

통합 셀 장면·장착 제어(`cn7_common/mount`)·실제 센서(손목 D405, 레이저)를 그대로 쓰고 AMR 이송·체결·시퀀서만 뺀 시험이다
(예전 장착 시험 셀과 같은 구성). 결과와 근거는 [트러블슈팅 TS-24](../docs/troubleshooting/장착로봇팔_트러블슈팅.md).
출력 `output/`은 Git에 올리지 않는다.

**상태(2026-12-02): 지금 게인 유지(보류).** ζ=1은 추종·정지 오차를 크게 줄였지만 운반 중 타이어 미끄러짐(4/20 > 0.5 mm)으로,
속도 피드포워드는 레이저 탐색 힘 오검출(20/20, 장착 12/20)로 불합격. 다음은 `move_line` 가속 제한 뒤 재시험(TS-24 6절).

| 파일 | 내용 |
|---|---|
| `gains.py` | 팔 joint1..6 게인 읽기·PhysX에 바로 넣고 다시 읽어 확인(USD 단위 deg ↔ 텐서 API rad) |
| `step_response.py` | 시험 1: 빈 그리퍼(HOME)·타이어 든 경유점에서 관절별 +5° 스텝과 5차 다항식 이동, 240 Hz 기록 |
| `make_candidates.py` | 1차 결과의 관절 관성으로 같은 Kp, ζ = 1.0 / 0.7 Kd 후보 |
| `analyze_steps.py` | 시험 1 지표·합격 판정(C1~C4)·그래프 |
| `mount_ab.py`, `run_ab.sh` | 시험 2: 전륜 두 대 장착 공정 A/B, 단계별 팔 추종 오차. `--ff`: 팔 속도 피드포워드(시험 전용 덧씌움) |
| `summarize_ab.py` | 시험 2 비교표(GOALS.md 합격선) |

```bash
O=wheel_mount_sim/gain_tune/output
~/isaacsim/python.sh wheel_mount_sim/gain_tune/step_response.py --gui --out $O/step_base          # 기준·관성
python3 wheel_mount_sim/gain_tune/make_candidates.py $O/step_base/steps.json > $O/candidates.json
~/isaacsim/python.sh wheel_mount_sim/gain_tune/step_response.py --gui --loads empty --candidates $O/candidates.json --out $O/step_cand
# 타이어 든 조건은 후보마다 새로 집는다(순간 스텝은 바퀴를 빠뜨려 공정 모양 이동만): TS-24
for c in base zeta1 zeta0.7; do ~/isaacsim/python.sh wheel_mount_sim/gain_tune/step_response.py --gui --loads loaded --only $c --candidates $O/candidates.json --out $O/loaded_$c; done
python3 wheel_mount_sim/gain_tune/analyze_steps.py $O/step_cand $O/loaded_base $O/loaded_zeta1 $O/loaded_zeta0.7
wheel_mount_sim/gain_tune/run_ab.sh ab_base base 1 10 -j 3
wheel_mount_sim/gain_tune/run_ab.sh ab_zeta1 zeta1 1 10 -j 3 --gains $O/candidates.json
wheel_mount_sim/gain_tune/run_ab.sh ab_base_ff base 1 10 -j 3 --ff
python3 wheel_mount_sim/gain_tune/summarize_ab.py $O/ab_base $O/ab_zeta1 $O/ab_base_ff
```
