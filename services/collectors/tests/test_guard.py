"""guard: 관제 PC가 아니면 수집기를 켜지 않는다."""
from services.collectors.guard import allowed_here, local_ips

HERE = """1: lo    inet 127.0.0.1/8 scope host lo\\       valid_lft forever
3: wlo1    inet 172.18.0.221/24 brd 172.18.0.255 scope global dynamic wlo1
5: enxc84d4429330b    inet 10.10.0.4/24 brd 10.10.0.255 scope global enxc84d4429330b"""
OTHER = """1: lo    inet 127.0.0.1/8 scope host lo
2: eno1    inet 10.10.0.2/24 brd 10.10.0.255 scope global eno1"""


def test_local_ips():
    assert local_ips(HERE) == {"127.0.0.1", "172.18.0.221", "10.10.0.4"}


def test_allowed_only_on_collector_pc():
    assert allowed_here(HERE, "10.10.0.4", force=False)
    assert not allowed_here(OTHER, "10.10.0.4", force=False)
    assert not allowed_here(HERE.replace("10.10.0.4/24", "10.10.0.40/24"), "10.10.0.4", force=False)


def test_force_skips_check():
    assert allowed_here(OTHER, "10.10.0.4", force=True)
