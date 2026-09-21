from sins_feas.pipeline import algorithm_hashes


def test_current_algorithm_sources_are_tracked():
    hashes = algorithm_hashes()
    assert set(hashes) == {
        "cpp/SafeFunction.cpp",
        "cpp/SafeFunction.h",
        "cpp/navi_algorithm.cpp",
        "cpp/navi_algorithm.h",
    }
    assert all(len(digest) == 64 for digest in hashes.values())
