from city_drive_lab.benchmark import summarize


def test_summary_excludes_failures_from_means():
    records = [
        {"scenario": "turn", "reached": True, "duration_s": 10, "rmse_m": 0.1},
        {"scenario": "turn", "reached": False, "duration_s": None, "rmse_m": None},
        {"scenario": "straight", "reached": False, "duration_s": None, "rmse_m": None},
    ]
    result = summarize(records)
    assert result["turn"]["success_rate"] == 0.5
    assert result["turn"]["mean_duration_s"] == 10
    assert result["straight"]["mean_rmse_m"] is None
