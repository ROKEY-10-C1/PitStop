"""Read-only ROS2 CDR MCAP import entry point."""
from .live import SCALARS,ARRAYS

MAX_MCAP_BYTES=128*1024*1024

def import_mcap(stream,payload,config=None):
    from .mcap_reader import read_mcap
    try:
        return read_mcap(stream,payload,config)
    except ImportError as error:
        raise ValueError("MCAP 라이브러리가 없습니다. requirements.txt를 설치하세요.") from error

def add_metrics(point, raw):
    for source, dest in SCALARS.items():
        if raw.get(source) is not None:
            point[dest] = raw[source]
    for key in ARRAYS:
        if raw.get(key) is not None:
            point[key] = raw[key]
