"""수집기는 관제 PC(중앙 DB와 같은 PC)에서 하나만 돈다. 다른 PC에서 켜면 같은 사이클이 DB에 두 번 들어간다."""
import os
import subprocess

COLLECTOR_IP = os.environ.get("CN7_COLLECTOR_IP", "10.10.0.4")
NOT_HERE = 3                                 # 이 종료 코드면 pm2가 다시 켜지 않는다(ecosystem.config.js stop_exit_codes)


def local_ips(ip_output=None):
    """`ip -4 -o addr` 출력에서 이 PC의 IPv4 주소들."""
    if ip_output is None:
        ip_output = subprocess.run(["ip", "-4", "-o", "addr"], capture_output=True, text=True).stdout
    out = set()
    for line in ip_output.splitlines():
        parts = line.split()
        if "inet" in parts:
            out.add(parts[parts.index("inet") + 1].split("/")[0])
    return out


def allowed_here(ip_output=None, allowed=COLLECTOR_IP, force=None):
    """이 PC에서 수집기를 켜도 되는가. CN7_COLLECTOR_FORCE=1이면 검사하지 않는다(시험용)."""
    if force is None:
        force = os.environ.get("CN7_COLLECTOR_FORCE") == "1"
    return force or allowed in local_ips(ip_output)
