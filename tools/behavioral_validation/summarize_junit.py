"""Relate native pytest JUnit cases, phase records and the planned BDD sample."""

import argparse
import csv
import json
from pathlib import Path, PurePosixPath
from xml.etree import ElementTree

from run_ros2 import sha256, utcnow, write_json


FIELDS = ("run", "launch", "bdd", "contract", "nodeid", "case", "native_outcome", "outcome",
          "category", "duration_s", "junit", "observations", "message")


def load_events(path):
    if not path.is_file():
        return []
    records = []
    for line in path.read_text().splitlines():
        try:
            records.append(json.loads(line))
        except json.JSONDecodeError:
            # A forcibly stopped process can leave an incomplete final line.
            records.append({"kind": "truncated_observation", "raw": line})
    return records


def junit_identity(nodeid):
    path, test = nodeid.split("::", 1)
    module = ".".join(PurePosixPath(path).with_suffix("").parts)
    return module, test


def native_outcome(cases, terminal):
    """JUnit is primary for recorded outcomes. Pytest phases disambiguate XPASS."""
    for case in cases:
        error = case.find("error")
        if error is not None:
            return "ERROR", error.get("message", "")
    for case in cases:
        failure = case.find("failure")
        if failure is not None:
            message = failure.get("message", "")
            return ("XPASS" if "[XPASS" in message else "FAIL"), message
    for case in cases:
        skipped = case.find("skipped")
        if skipped is not None:
            return ("XFAIL" if skipped.get("type") == "pytest.xfail" else "SKIP"), skipped.get("message", "")
    if terminal and terminal.get("outcome") == "passed" and terminal.get("wasxfail") is not None:
        return "XPASS", terminal["wasxfail"]
    return "PASS", ""


def classify(outcome, events, log, timed_out, has_inner):
    if outcome == "NOT_RUN":
        if timed_out:
            return "TIMEOUT", "timeout"
        if "Nodes never reached 'active'" in log or "Nodes never came online" in log:
            return outcome, "initialization"
        return outcome, "incomplete" if has_inner else "infrastructure"
    step_error = next((row for row in events if row["kind"] == "step_error"), {})
    error_type = step_error.get("exception_type")
    step_type = step_error.get("step_type")
    if error_type == "TimeoutExpired":
        return ("TIMEOUT" if outcome in ("FAIL", "ERROR") else outcome), "timeout"
    if error_type == "MissingObservation":
        return ("INCONCLUSIVE" if outcome in ("FAIL", "ERROR") else outcome), "capture"
    if outcome == "PASS" and any(
        row["kind"] == "csv_capture" and row.get("topic") != "/persist"
        and row["duration_s"] < row["requested_s"]
        for row in events
    ):
        return "INCONCLUSIVE", "capture"
    if outcome in ("FAIL", "ERROR", "XFAIL"):
        if step_type == "then" and error_type == "AssertionError":
            return outcome, "behavior"
        if step_type == "given" or any(
            row.get("phase") == "setup" and row.get("outcome") == "failed" for row in events
        ):
            return outcome, "initialization"
        if step_type == "when" or error_type == "KeyError":
            return outcome, "capture"
        return outcome, "infrastructure" if outcome == "ERROR" else "unclassified"
    return outcome, "oracle" if outcome == "PASS" else "pytest"


def results(run):
    manifest = json.loads((run / "manifest.json").read_text())
    sample_path = run / "derived" / "selection.json"
    sample = {}
    if sample_path.exists():
        for bdd, entry in json.loads(sample_path.read_text())["sample"].items():
            sample.update({nodeid: (bdd, entry["contract"]) for nodeid in entry["cases"]})
    commands = json.loads((run / "commands.json").read_text())
    timeouts = {Path(cmd["log"]).parent.name for cmd in commands
                if cmd.get("interrupted") == "TimeoutExpired" and Path(cmd["log"]).name == "launch.log"}
    rows = []
    for launch in manifest["launch_plan"]:
        label = launch["id"]
        directory = run / "native" / label
        log_path = directory / "launch.log"
        log = log_path.read_text(errors="replace") if log_path.is_file() else ""
        inner = directory / "inner"
        junit = inner / "junit.xml"
        observations = inner / "observations.jsonl"
        status_path = inner / "status.json"
        status = json.loads(status_path.read_text()) if status_path.is_file() else {}
        timed_out = label in timeouts or status.get("timeout", False)
        native_cases = {}
        if junit.is_file():
            try:
                for case in ElementTree.parse(junit).iter("testcase"):
                    key = case.get("classname"), case.get("name")
                    native_cases.setdefault(key, []).append(case)
            except ElementTree.ParseError:
                log += "\nJUnit interno incompleto"
        all_events = load_events(observations)
        for nodeid in launch["expected"]:
            identity = junit_identity(nodeid)
            cases = native_cases.get(identity, [])
            events = [row for row in all_events if row.get("nodeid") == nodeid
                      or (row.get("test") or "").rsplit(" (", 1)[0] == nodeid]
            terminal = next((row for row in events if row["kind"] == "pytest_report"
                             and row["phase"] == "call"), None)
            outcome, message = native_outcome(cases, terminal) if cases else ("NOT_RUN", "")
            recorded = outcome
            if outcome == "PASS" and status.get("returncode") is None:
                outcome, message = "NOT_RUN", "JUnit emitted before confirmed subprocess completion"
            outcome, category = classify(outcome, events, log, timed_out, inner.is_dir())
            bdd, contract = sample.get(nodeid, ("", ""))
            rows.append({
                "run": manifest["id"], "launch": label, "bdd": bdd, "contract": contract,
                "nodeid": nodeid, "case": identity[1], "native_outcome": recorded,
                "outcome": outcome, "category": category,
                "duration_s": sum(float(case.get("time", 0)) for case in cases) if cases else None,
                "junit": junit.relative_to(run).as_posix() if cases else "",
                "observations": observations.relative_to(run).as_posix() if events else "",
                "message": message,
            })
    return rows


def write_rows(output, rows):
    with (output / "cases.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    write_json(output / "cases.json", rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    hashes = json.loads((args.run / "sha256.json").read_text())
    mismatched = [name for name, digest in hashes.items()
                  if not (args.run / name).is_file() or sha256(args.run / name) != digest]
    if mismatched:
        raise ValueError(f"Evidence artifacts missing or modified: {mismatched}")
    rows = results(args.run)
    args.output.mkdir(parents=True)
    write_rows(args.output, rows)
    source = args.run / "sha256.json"
    write_json(args.output / "source.json", {
        "run": str(args.run), "native_hash_inventory": sha256(source),
        "derived_at": utcnow(), "script_sha256": sha256(Path(__file__)),
        "fields": FIELDS, "junit_key": "testcase[@classname, @name]",
        "duration_s": "sum of JUnit testcase.@time for the native case",
        "categories": "JUnit + pytest observed phases/step errors + launch and process completion",
    })
    counts = {}
    for row in rows:
        counts[row["outcome"]] = counts.get(row["outcome"], 0) + 1
    lines = ["# Resultados do pytest interno", "", f"Execução `{args.run.name}`.",
             "", "| Resultado | Casos |", "|---|---:|"]
    lines.extend(f"| {name} | {count} |" for name, count in sorted(counts.items()))
    lines.extend(["", "[Casos e referências nativas](cases.csv) · [Campos e derivação](source.json)"])
    (args.output / "report.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
