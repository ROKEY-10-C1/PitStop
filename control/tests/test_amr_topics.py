"""AMR별 ROS 이름 /amr_<k>/ (2026-12-02 주문 주도 공정 2단계)."""
import pytest

from control.amr_topics import (AMR_COUNT, amr_name, amr_node, amr_ns, amr_prim, amr_topic, amr_topics,
                                   split_amr_node, split_amr_topic)


def test_names():
    assert amr_name(1) == "amr_1" and amr_ns(2) == "/amr_2" and amr_topic(3, "state") == "/amr_3/state"
    assert amr_topic(1, "/cmd_vel") == "/amr_1/cmd_vel"
    assert amr_topics("work_station") == tuple("/amr_%d/work_station" % k for k in range(1, AMR_COUNT + 1))


def test_out_of_range():
    for k in (0, AMR_COUNT + 1):
        with pytest.raises(ValueError):
            amr_topic(k, "state")


def test_split():
    assert split_amr_topic("/amr_2/state") == (2, "state")
    assert split_amr_topic("amr_1/scan_front_left") == (1, "scan_front_left")
    for t in ("/amr/state", "/amr_9/state", "/wheel_cell/amr_release", "", None):
        assert split_amr_topic(t) is None


def test_prim_and_node_names_keep_amr1_legacy():
    """AMR 1은 예전 이름 그대로(그래프·장면이 그대로), 2 이상은 접미사 _<k>."""
    assert amr_prim(1) == "/World/RosAmr" and amr_prim(2) == "/World/RosAmr_2" and amr_prim(3) == "/World/RosAmr_3"
    assert amr_node("CmdVel", 1) == "CmdVel" and amr_node("SafetyPub", 3) == "SafetyPub_3"
    with pytest.raises(ValueError):
        amr_node("CmdVel", 4)


def test_split_amr_node_roundtrip():
    for base in ("CmdVel", "LiftCmd", "AmrState", "SafetyField", "ScanFL"):
        for k in range(1, AMR_COUNT + 1):
            assert split_amr_node(amr_node(base, k)) == (base, k)
    # AMR 번호가 아닌 숫자 접미사·접미사 없는 이름은 AMR 1의 그대로의 이름
    assert split_amr_node("Cmd_mount_left") == ("Cmd_mount_left", 1)
    assert split_amr_node("Fb_amr") == ("Fb_amr", 1)
    assert split_amr_node("State_x_9") == ("State_x_9", 1)
