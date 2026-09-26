from pathlib import Path


def test_gnss_validity_uses_all_health_inputs():
    source = (Path(__file__).resolve().parents[1] / "cpp" / "navi_algorithm.cpp").read_text()
    required = ["Gnss.H_dop < NAVI_DOP_TH", "Gnss.V_dop < NAVI_DOP_TH",
                "Gnss.P_dop < NAVI_DOP_TH", "Gnss.SatsNum >= NAVI_SATNUM_TH",
                "Gnss.LCT_flg", "pulse_flg_valid", "data_flg_valid", "clock_abnormal"]
    assert all(token in source for token in required)
