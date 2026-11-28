"""Combine independent coverage.py campaigns while preserving every input."""

import argparse
import json
import os
import sys
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4

import coverage_evidence
from run_ros2 import REPORTS, ROOT, git, invoke, sha256, utcnow, write_json


def compatible_source(manifest):
    settings = manifest["coverage"]
    prefixes = tuple(f"{name}/" for name in settings["source"])
    hashes = {
        name: digest for name, digest in manifest["test_sources"].items()
        if name.startswith(prefixes)
    }
    return settings["source"], settings["omit"], settings["version"], hashes


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, default=REPORTS / "coverage/union")
    args = parser.parse_args()
    if len(set(path.resolve() for path in args.runs)) < 2:
        parser.error("Provide at least two distinct coverage run directories")
    if "COVERAGE_PROCESS_START" in os.environ:
        parser.error("Unset COVERAGE_PROCESS_START before combining saved datasets")

    manifests = [json.loads((path / "manifest.json").read_text()) for path in args.runs]
    sources, omit, version, hashes = compatible_source(manifests[0])
    if any(compatible_source(other) != (sources, omit, version, hashes) for other in manifests[1:]):
        parser.error("Incompatible production sources or instrumentation scopes")
    if any(sha256(ROOT / name) != digest for name, digest in hashes.items()):
        parser.error("Check out the production sources used by the input campaigns")
    if any(not data["coverage"]["report_generated"] for data in manifests):
        parser.error("All inputs must have a completed native coverage report")
    inputs = [(path / data["coverage"]["report_directory"] / "combined.sqlite").resolve()
              for path, data in zip(args.runs, manifests)]
    input_hashes = [sha256(path) for path in inputs]
    for directory, path, digest in zip(args.runs, inputs, input_hashes):
        hashes = json.loads((directory / "sha256.json").read_text())
        if hashes.get(str(path.relative_to(directory.resolve()))) != digest:
            parser.error(f"Combined input database was modified: {path}")

    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid4().hex[:8]
    run = args.output.resolve() / run_id
    output = run / "native"
    output.mkdir(parents=True)
    print(f"Coverage union {run_id}: {run}")
    (run / "git_head.txt").write_text(git("rev-parse", "HEAD"))
    (run / "git_status.txt").write_text(git("status", "--porcelain=v1"))
    (run / "git_diff.patch").write_text(git("diff", "--binary", "HEAD"))
    manifest = {
        "id": run_id, "branch": git("branch", "--show-current").strip(),
        "repository": git("remote", "get-url", "origin").strip(),
        "head": (run / "git_head.txt").read_text().strip(), "started_at": utcnow(),
        "evidence": "derived from native coverage databases", "scope": "union",
        "sources": sources, "omit": omit, "coverage_version": version,
        "inputs": [{"run": data["id"], "scope": data["scope"], "head": data["head"],
                    "tests_and_reports_success": data["success"], "path": str(path), "sha256": digest}
                   for data, path, digest in zip(manifests, inputs, input_hashes)],
    }
    config = coverage_evidence.write_config(run, [ROOT / name for name in sources])
    commands = []

    def execute(argv, log, timeout):
        entry = invoke(argv, cwd=ROOT, env=os.environ.copy(), log=log, timeout=timeout)
        commands.append(entry)
        write_json(run / "commands.json", commands)
        return entry["returncode"] == 0 and "interrupted" not in entry

    success = coverage_evidence.generate(output, config, inputs, execute, full=True)
    manifest.update(success=success, ended_at=utcnow())
    write_json(run / "manifest.json", manifest)
    write_json(run / "sha256.json", {
        str(file.relative_to(run)): sha256(file)
        for file in sorted(run.rglob("*")) if file.is_file() and file.name != "sha256.json"
    })
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
