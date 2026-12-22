import csv
import io
import json
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_results import FIELDS, read_results, summarize


GOOD = ("A", "001", "world", "map", "0", "0", "1", "1", "false", "plan_failed",
        "1.2", "0.0", "0", "0.96", "0", "a" * 40)


def stream_with(*rows):
    stream = io.StringIO()
    writer = csv.writer(stream)
    writer.writerow(FIELDS)
    writer.writerows(rows)
    stream.seek(0)
    return stream


def test_distinct_trial_and_exact_false():
    rows = read_results(stream_with(GOOD))
    assert rows["A", "001"]["success"] == "false"


@pytest.mark.parametrize("column,value", [
    (8, "False"), (8, "true"), (9, "unknown"), (10, "NaN"), (12, "-1"), (15, "a\nb"),
])
def test_invalid_values_are_rejected(column, value):
    row = list(GOOD)
    row[column] = value
    with pytest.raises(ValueError):
        read_results(stream_with(row))


def test_duplicate_rejected():
    with pytest.raises(ValueError, match="duplicate"):
        read_results(stream_with(GOOD, GOOD))


def test_unclosed_quote_cannot_consume_following_trial():
    stream = stream_with(GOOD)
    broken = stream.getvalue().rstrip() + ',"unterminated\n' + ",".join(GOOD)
    with pytest.raises(csv.Error):
        read_results(io.StringIO(broken))


def test_negative_controls_are_counted_by_scenario(tmp_path):
    results = tmp_path / "results.csv"
    manifests = tmp_path / "manifests"
    manifests.mkdir()
    rows = [(scenario, *GOOD[1:]) for scenario in ("C_NEG", "C_OUT")]
    results.write_text(stream_with(*rows).getvalue())
    for scenario, *fields in rows:
        row = dict(zip(FIELDS, (scenario, *fields)))
        row.update(measurement_valid=True, expected_behavior_pass=scenario == "C_NEG")
        (manifests / f"{scenario}_001.json").write_text(json.dumps(row))

    summary = summarize(results)
    assert summary["C_NEG"]["expected_behavior_pass"] == 1
    assert summary["C_OUT"]["expected_behavior_pass"] == 0
