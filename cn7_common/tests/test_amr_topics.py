"""AMR별 ROS 이름 /amr_<k>/ (2026-12-02 주문 주도 공정 2단계)."""
import pytest

from cn7_common.amr_topics import AMR_COUNT, amr_name, amr_ns, amr_topic, amr_topics, split_amr_topic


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
