"""Known JUnit outcomes and scope-incomplete counterexamples."""

import json
import os
import subprocess
import sys
from xml.etree import ElementTree

import pytest

import coverage_evidence
from summarize_junit import classify, junit_identity, native_outcome


def test_parameterized_junit_identity_preserves_spaces():
    assert junit_identity("steps/test_check.py::test_reading[the thermometer]") == (
        "steps.test_check", "test_reading[the thermometer]",
    )


@pytest.mark.parametrize("child,outcome", [
    ("", "PASS"),
    ('<error message="setup"/>', "ERROR"),
    ('<failure message="mismatch"/>', "FAIL"),
    ('<failure message="[XPASS(strict)] unexpected"/>', "XPASS"),
    ('<skipped type="pytest.xfail" message="known"/>', "XFAIL"),
    ('<skipped type="pytest.skip" message="skip"/>', "SKIP"),
])
def test_native_outcomes(child, outcome):
    case = ElementTree.fromstring(f"<testcase>{child}</testcase>")
    assert native_outcome([case], None)[0] == outcome


@pytest.mark.parametrize("reason", ["known", ""])
def test_nonstrict_xpass_uses_pytest_phase(reason):
    case = ElementTree.fromstring("<testcase/>")
    assert native_outcome([case], {"outcome": "passed", "wasxfail": reason}) == ("XPASS", reason)


def test_timeout_and_missing_setup_are_not_behavior_passes():
    assert classify("NOT_RUN", [], "", True, False) == ("TIMEOUT", "timeout")
    assert classify("NOT_RUN", [], "Nodes never came online", False, False) == ("NOT_RUN", "initialization")
    assert classify("NOT_RUN", [], "", False, True) == ("NOT_RUN", "incomplete")


def test_classification_distinguishes_oracle_violation_from_inconclusive_capture():
    error = {"kind": "step_error", "step_type": "then", "exception_type": "AssertionError"}
    assert classify("FAIL", [error], "", False, True) == ("FAIL", "behavior")
    error["exception_type"] = "MissingObservation"
    assert classify("FAIL", [error], "", False, True) == ("INCONCLUSIVE", "capture")


def test_native_coverage_combines_complementary_branches_and_retains_profiles(tmp_path):
    source = tmp_path / "production"
    source.mkdir()
    (source / "logic.py").write_text("def choose(value):\n    if value:\n        return 1\n    return 2\n")
    script = tmp_path / "sensor"
    script.write_text("from logic import choose\nimport sys\nchoose(int(sys.argv[1]))\n")
    output = tmp_path / "native"
    output.mkdir()
    config = coverage_evidence.write_config(output, [source])
    env = coverage_evidence.environment(dict(os.environ, PYTHONPATH=str(source)), output, config)
    for value in ("0", "1"):
        subprocess.run([sys.executable, str(script), value], cwd=tmp_path, env=env, check=True)

    def execute(argv, log, timeout):
        with log.open("wb") as stream:
            return subprocess.run(argv, cwd=tmp_path, stdout=stream, stderr=subprocess.STDOUT,
                                  timeout=timeout).returncode == 0

    raw = output / "raw"
    assert len(coverage_evidence.inventory(tmp_path, output)["profiles"]) == 2
    assert coverage_evidence.generate(output, config, [raw], execute, full=True)
    totals = json.loads((output / "report.json").read_text())["totals"]
    assert totals["covered_lines"] == totals["num_statements"] == 4
    assert totals["covered_branches"] == totals["num_branches"] == 2
    assert len(list(raw.glob("coverage.sqlite.*"))) == 2


def test_launch_process_record_may_share_the_unittest_status_line():
    log = ("test_bdd_scenarios ... [INFO] [patient-1]: process started with pid [124]\n"
           "[patient-1] [WARN] [1795886597.85] [patient_node]: Warning text\n")
    assert coverage_evidence.launched_processes(log)[124]["ros_loggers"] == ["patient_node"]


def test_native_pass_with_a_shortened_capture_is_inconclusive():
    capture = {"kind": "csv_capture", "topic": "/target_system_data",
               "duration_s": 8.83, "requested_s": 12}
    assert classify("PASS", [capture], "", False, True) == ("INCONCLUSIVE", "capture")
    capture["topic"] = "/persist"
    assert classify("PASS", [capture], "", False, True) == ("PASS", "oracle")
