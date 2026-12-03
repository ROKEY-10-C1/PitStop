# 통합 셀 체결 반복 시험

저장소 루트에서 실행한다. 통합 셀의 `omnigraph/run_headless.py`, USD 자산, 체결 제어와 D455 비전 계산을 사용한다. ROS 도메인 기본값은 199이며, 시험은 같은 비전 계산을 Isaac 프로세스 안에서 실행한다.

```bash
./wheel_fasten_sim/bench/bench.sh --runs 1 --corners all
./wheel_fasten_sim/bench/bench.sh --runs 10 --label=front10
./wheel_fasten_sim/bench/bench.sh --gui --runs 1
```

기본은 전륜이다. `--corners all`은 전륜 체결과 장착 캐리지 이동, 재장전, 후륜 체결까지 실행한다. AMR 주행·도킹, 타이어 배출구 판별, 장착 로봇의 가조립은 건너뛴다. 휠은 B 공칭 위치의 허브 축과 스터드 위상에 맞춰 초기화한다. 축 방향 틈은 기본 0.1 mm(`--wheel-gap-mm`), 체결 명령까지 안정화는 기본 1초(`--settle`)다. `--seeds=1350363886`처럼 시드를 지정할 수 있다.

실행마다 `bench/results/<실행>/scene/`에 최신 통합 셀 빌더로 장면을 생성한다. 같은 배치의 이후 회차는 그 장면을 재사용하며, `--build`를 붙이면 회차마다 다시 빌드한다. 시험 장면과 결과는 Git 추적에서 제외한다.

## 비교와 결과

```bash
./wheel_fasten_sim/bench/bench.sh --ab --seeds=1962232844,50699728,818583811
./wheel_fasten_sim/bench/bench.sh --runs 1 --step-test --gains kp4_zeta1.5
./wheel_fasten_sim/bench/bench.sh --compare=vision --runs 5 --corners all
./wheel_fasten_sim/bench/bench.sh --sweep=hub --runs 10
python3 wheel_fasten_sim/bench/summarize.py <결과_폴더>
python3 wheel_fasten_sim/bench/plot.py step <결과_폴더>
```

- 기본 `--gains asset`은 통합 장면의 관절 게인을 사용한다. 후보 게인은 시험 프로세스의 PhysX 관절에만 적용한다.
- `--ab`는 같은 시드 목록에서 깊이 재검출을 끈 조건과 켠 조건을 비교한다. 결과의 안착 오차는 시뮬레이션 참값 기준이다.
- `--vision=off`는 참값 체결(통합 셀 `CN7_FASTEN_VISION=0`, 첫 접근 전 PARK 경유)로 돈다. `--compare=vision`은 같은 시드로 참값(`truth/`)과 비전(`vision/`)을 차례로 돌려 시간·정밀도를 비교한다.
- `--sweep=hub`는 같은 시드로 `bench.sh`의 `HUB_CONDITIONS`(허브 x·y·z 편차, 요, 캠버, 복합) 조건마다 하위 폴더에 돌린다. 한 조건만 보려면 `--hub-offset-mm=x,y,z`, `--hub-yaw-deg`, `--hub-camber-deg`를 직접 준다. 실제 허브가 B 도킹 공칭에서 벗어난 상황을, 허브는 두고 첫 관측 자세에 그 역변환을 적용해 만든다. 카메라가 보는 허브의 상대 자세는 같지만, 차체가 실제로 움직이지 않으므로 팔 도달 범위·차 간섭의 변화는 포함하지 않는다.
- 조건 비교 결과는 상위 폴더 `summary.md`(`summarize.py --conditions <폴더>`)에 조건별 성공, 첫 촬영 합의, 재관측, 명령→완료·관측·접근 시간, 진입·안착 오차로 남고, 하위 폴더마다 상세 `summary.md`가 있다.
- 요약의 "휠 가조립 축 방향 틈·기울기"는 체결 명령 시점 휠–허브 상대 자세다. 체결 완료 판정(너트 안착)과 별개로 휠이 허브 면에 붙었는지 본다.
- `meta.json`에는 실행 인자와 Git 상태, 장면 해시가 있다. `runs.jsonl`에는 회차별 체결 상태·시간·판정이, `fasten.jsonl`에는 통합 체결 계측이 남는다. `summary.md`는 결과를 요약한다.
- 그래프 생성에는 Python의 NumPy와 Matplotlib가 필요하다. `plot.py fasten <결과_폴더>`는 체결 중 추종 오차를 그린다.
