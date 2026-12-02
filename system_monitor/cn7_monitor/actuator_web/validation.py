"""Shared validation for real measurement imports."""
import math

MAX_POINTS=50000
ROBOT_IDS=('mount','fasten')

def finite(value,name='값'):
    if isinstance(value,bool):raise ValueError(f'{name}: 숫자를 입력하세요.')
    try:value=float(value)
    except (TypeError,ValueError):raise ValueError(f'{name}: 숫자를 입력하세요.')
    if not math.isfinite(value):raise ValueError(f'{name}: 유한한 숫자여야 합니다.')
    return value
