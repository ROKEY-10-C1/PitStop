"""Local-machine metrics only. Never fabricate remote Isaac Sim metrics."""
import shutil
import subprocess
import time
from PySide6.QtCore import QThread, Signal

class SystemWorker(QThread):
    metrics = Signal(object)
    def run(self):
        try:
            import psutil
        except ImportError:
            self.metrics.emit({"error":"psutil 미설치", "cpu":None,"ram":None,"gpu":None})
            return
        psutil.cpu_percent()
        gpu_tool = shutil.which("nvidia-smi")
        while not self.isInterruptionRequested():
            values = {"cpu":psutil.cpu_percent(), "ram":psutil.virtual_memory().percent,
                      "ram_used_gb":psutil.virtual_memory().used/(1024**3),
                      "gpu":None, "vram":None, "gpu_error":""}
            if gpu_tool:
                try:
                    flags = {"creationflags":subprocess.CREATE_NO_WINDOW} if hasattr(subprocess,"CREATE_NO_WINDOW") else {}
                    output = subprocess.run([gpu_tool,"--query-gpu=utilization.gpu,memory.used,memory.total",
                                             "--format=csv,noheader,nounits"],
                                            capture_output=True,text=True,timeout=2,check=True,**flags)
                    devices = []
                    for line in output.stdout.strip().splitlines():
                        util,used,total = (float(x.strip()) for x in line.split(","))
                        devices.append({"util":util,"used":used,"total":total})
                    values["gpu"] = devices
                except Exception as exc:
                    values["gpu_error"] = str(exc)[:180]
            self.metrics.emit(values)
            for _ in range(20):
                if self.isInterruptionRequested():
                    return
                self.msleep(100)
