"""Run and resume the CN7 front-fastening pose search in Isaac Sim."""
import argparse
import faulthandler
import json
import os
from pathlib import Path
import sys
import traceback

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path[:0] = [str(HERE.parent), str(REPO / "wheel_cell"), str(REPO)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=HERE / "results")
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--config", type=Path)
    parser.add_argument("--baseline-only", action="store_true")
    parser.add_argument("--calibrate-only", action="store_true")
    parser.add_argument("--envs", type=int, choices=(1, 2, 4, 8, 16))
    parser.add_argument("--budget", type=int, choices=range(1, 257), metavar="1..256", default=256)
    args = parser.parse_args()
    if args.gui and not args.config:
        parser.error("--gui needs --config")
    if os.environ.get("CN7_OPT_TRACE"):
        faulthandler.dump_traceback_later(20, repeat=True, file=sys.stdout)
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": not args.gui, "multi_gpu": False})
    try:
        from bench import build_template, run_batch
        template, baseline = build_template()
        print("TEMPLATE", baseline, flush=True)
        if args.config:
            config = json.loads(args.config.read_text())
            config = dict(baseline, **config.get("candidate", config))
            trials, _ = run_batch(app, template, [config], baseline, gui=args.gui)
            print("RESULT", {k:v for k,v in trials[0].items() if k != "trajectory"}, flush=True)
            return int(not trials[0]["success"])
        from search import search
        return search(app, template, baseline, args)
    except Exception:
        traceback.print_exc(file=sys.stdout)
        sys.stdout.flush()
        app.close()
        return 1
    finally:
        if app.is_running():
            app.close()


if __name__ == "__main__":
    raise SystemExit(main())
