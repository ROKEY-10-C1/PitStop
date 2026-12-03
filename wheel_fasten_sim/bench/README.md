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
python3 wheel_fasten_sim/bench/summarize.py <결과_폴더>
python3 wheel_fasten_sim/bench/plot.py step <결과_폴더>
```

- 기본 `--gains asset`은 통합 장면의 관절 게인을 사용한다. 후보 게인은 시험 프로세스의 PhysX 관절에만 적용한다.
- `--ab`는 같은 시드 목록에서 깊이 재검출을 끈 조건과 켠 조건을 비교한다. 결과의 안착 오차는 시뮬레이션 참값 기준이다.
- `meta.json`에는 실행 인자와 Git 상태, 장면 해시가 있다. `runs.jsonl`에는 회차별 체결 상태·시간·판정이, `fasten.jsonl`에는 통합 체결 계측이 남는다. `summary.md`는 결과를 요약한다.
- 그래프 생성에는 Python의 NumPy와 Matplotlib가 필요하다. `plot.py fasten <결과_폴더>`는 체결 중 추종 오차를 그린다.
