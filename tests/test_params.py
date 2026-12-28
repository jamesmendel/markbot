import pytest

from tools import params

REFERENCE = {
    "MODE": {"Values": {"0": "Off", "4": "On"}},
    "BITS": {"Bitmask": {"1": "Circle", "2": "Polygon"}},
    "SIZE": {"Range": {"low": "1", "high": "10"}},
}


def test_check_reports_each_kind_of_mistake():
    assert params.check({"MODE": 4, "BITS": 6, "SIZE": 10}, REFERENCE) == []
    bad = {"BRD_SAFETYENABLE": 0, "MODE": 3, "BITS": 9, "SIZE": 11}
    assert len(params.check(bad, REFERENCE)) == 4


def test_load_rejects_duplicates_and_junk(tmp_path):
    f = tmp_path / "x.param"
    f.write_text("A,1\nA,2\n")
    with pytest.raises(ValueError, match="twice"):
        params.load(f)
    f.write_text("A,one\n")
    with pytest.raises(ValueError, match="NAME,VALUE"):
        params.load(f)


@pytest.mark.parametrize("label", params.SETS)
def test_our_files_match_ardupilot_reference(label):
    if not params.REFERENCE.exists():
        pytest.skip("run ./mb setup first")
    assert params.check(params.merge(params.SETS[label]), params.load_reference()) == []


@pytest.mark.parametrize("label", params.SETS)
def test_approved_failure_behavior(label):
    s = params.merge(params.SETS[label])
    loiter, stop, go_home = 6, 2, 1
    assert s["FENCE_ACTION"] == s["BATT_FS_LOW_ACT"] == loiter
    assert s["FS_ACTION"] == go_home and s["FS_GCS_ENABLE"] == 1
    assert s["BATT_FS_CRT_ACT"] == stop
    assert s["BATT_CRT_MAH"] < s["BATT_LOW_MAH"]
    assert s["BATT_CRT_VOLT"] < s["BATT_LOW_VOLT"]
    assert s["MIS_DONE_BEHAVE"] == 1
    assert 31 in [v for k, v in s.items() if k.startswith("RC") and k.endswith("_OPTION")]
