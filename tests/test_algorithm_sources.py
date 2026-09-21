from pathlib import Path

from sins_feas.pipeline import algorithm_hashes


def test_current_algorithm_sources_are_tracked():
    hashes = algorithm_hashes()
    assert set(hashes) == {
        "cpp/SafeFunction.cpp",
        "cpp/SafeFunction.h",
        "cpp/navi_algorithm.cpp",
        "cpp/navi_algorithm.h",
        "cpp/sins_driver.cpp",
        "cpp/CMakeLists.txt",
    }
    assert all(len(digest) == 64 for digest in hashes.values())


def test_gnss_validity_uses_all_health_inputs():
    source = (Path(__file__).resolve().parents[1] / "cpp" / "navi_algorithm.cpp").read_text()
    required = ["Gnss.H_dop < NAVI_DOP_TH", "Gnss.V_dop < NAVI_DOP_TH",
                "Gnss.P_dop < NAVI_DOP_TH", "Gnss.SatsNum >= NAVI_SATNUM_TH",
                "Gnss.LCT_flg", "pulse_flg_valid", "data_flg_valid", "clock_abnormal"]
    assert all(token in source for token in required)
