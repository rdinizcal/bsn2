"""Execute existing ROS 2 test entry points and preserve their evidence."""

import argparse
import hashlib
import json
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone
from importlib import metadata
from pathlib import Path
from uuid import uuid4

import coverage_evidence

ROOT = Path(__file__).resolve().parents[2]
FEATURES = ROOT / "features"
REPORTS = ROOT / "reports/behavioral_validation"
SAMPLE_PATH = Path(__file__).with_name("sample.json")
PACKAGES = ("adaptation", "central_hub", "patient", "sensor", "shared_components", "system_monitor")
VERSIONS = ("pytest", "pytest-bdd", "pytest-cov", "coverage", "colcon-core", "colcon-ros",
            "launch", "launch-ros", "launch-testing", "launch-testing-ros",
            "rclpy", "ros2cli", "numpy", "lark", "PyYAML", "setuptools")
PYTEST = [sys.executable, "-m", "pytest"]
MANAGING_FILE = "steps/test_managing_system.py"
MANAGING_BEHAVIOR = (
    "test_sampling_rate_increases_", "test_sampling_rate_decreases_",
    "test_an_adaptation_command_is_issued_", "test_no_adaptation_is_triggered_",
    "test_a_failed_adaptation_attempt_",
)


def utcnow():
    return datetime.now(timezone.utc).isoformat()


def write_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def sha256(path):
    with path.open("rb") as contents:
        return hashlib.file_digest(contents, "sha256").hexdigest()


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True)


def invoke(argv, *, cwd, env, log, timeout):
    """Log the native stream as it arrives and give launch time to shut down."""
    command = {"argv": argv, "cwd": str(cwd), "log": str(log),
               "started_at": utcnow(), "timeout_s": timeout}
    print(f"{shlex.join(argv)} -> {log}", flush=True)
    started = time.monotonic()
    with log.open("xb") as stream:
        process = subprocess.Popen(argv, cwd=cwd, env=env, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        try:
            process.wait(timeout=timeout)
        except (subprocess.TimeoutExpired, KeyboardInterrupt) as error:
            command["interrupted"] = type(error).__name__
            try:
                # launch_testing handles SIGINT in its own main process.
                process.send_signal(signal.SIGINT)
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            if isinstance(error, KeyboardInterrupt):
                raise
    command.update(returncode=process.returncode, ended_at=utcnow(),
                   duration_s=time.monotonic() - started)
    return command


def collect_nodeids(log):
    return [line.strip() for line in log.read_text().splitlines()
            if line.startswith("steps/") and "::" in line]


def groups(sample, chosen, explicit, individual, all_nodeids):
    if all_nodeids is not None and explicit:
        planned = []
        for index, nodeid in enumerate(explicit, start=1):
            steps = nodeid.split("::", 1)[0]
            label = Path(steps).stem.removeprefix("test_")
            planned.append((f"{label}-case-{index:02d}", steps, [nodeid], [nodeid]))
        return planned
    if not chosen and not explicit and all_nodeids is not None:
        suites = sorted({nodeid.split("::", 1)[0] for nodeid in all_nodeids})
        planned = []
        for suite in suites:
            name = Path(suite).stem.removeprefix("test_")
            expected = [nodeid for nodeid in all_nodeids if nodeid.split("::", 1)[0] == suite]
            if suite == MANAGING_FILE:
                # Each adaptation scenario can alter live state. Give it a fresh stack.
                behavior = [nodeid for nodeid in expected
                            if nodeid.split("::", 1)[1].startswith(MANAGING_BEHAVIOR)]
                topology = [nodeid for nodeid in expected if nodeid not in behavior]
                planned.append((name + "-topology", suite, topology, topology))
                planned.extend((f"{name}-behavior-{index}", suite, [nodeid], [nodeid])
                               for index, nodeid in enumerate(behavior, start=1))
            else:
                planned.append((name, suite, [], expected))
        return planned

    planned = []
    for tag in chosen or sample:
        cases = sample[tag]["cases"]
        selected = [nodeid for nodeid in cases if not explicit or nodeid in explicit]
        if individual or explicit:
            planned.extend((f"{tag}-{cases.index(nodeid) + 1:02d}", nodeid.split("::", 1)[0],
                            [nodeid], [nodeid]) for nodeid in selected)
        elif selected:
            planned.append((tag, selected[0].split("::", 1)[0], selected, selected))
    return planned


def source_inventory():
    paths = git("ls-files", "-z", "features", *PACKAGES, "bsn_interfaces",
                "tools/behavioral_validation").split("\0")
    return {name: sha256(ROOT / name) for name in paths if name and (ROOT / name).is_file()}


def dependencies(path, env):
    lines = [sys.version, f"Python executable: {sys.executable}", os.uname().release]
    lines.extend(Path("/etc/os-release").read_text().splitlines())
    for name in VERSIONS:
        try:
            value = metadata.version(name)
        except metadata.PackageNotFoundError:
            value = "not installed"
        lines.append(f"{name}: {value}")
    for name in ("ROS_DISTRO", "ROS_DOMAIN_ID", "ROS_AUTOMATIC_DISCOVERY_RANGE",
                 "RMW_IMPLEMENTATION", "PYTHONPATH", "AMENT_PREFIX_PATH",
                 "COLCON_PREFIX_PATH", "LD_LIBRARY_PATH"):
        lines.append(f"{name}={env.get(name, '')}")
    path.write_text("\n".join(lines) + "\n")


def run(args):
    if os.environ.get("ROS_DISTRO") != "jazzy":
        raise RuntimeError("Source ROS 2 Jazzy and the colcon overlay before invoking this runner")
    sample = json.loads(SAMPLE_PATH.read_text())
    wanted = {nodeid for entry in sample.values() for nodeid in entry["cases"]}
    if args.nodeid and args.scenario:
        raise ValueError("--nodeid cannot be mixed with --scenario")
    if len(set(args.nodeid)) != len(args.nodeid):
        raise ValueError("--nodeid accepts distinct pytest node IDs")

    status = git("status", "--porcelain=v1", "--untracked-files=all")
    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid4().hex[:8]
    default_output = REPORTS / "coverage" / args.scope if args.coverage else REPORTS / "ros2" / args.version
    path = (args.output or default_output).resolve() / run_id
    native = path / "native"
    native.mkdir(parents=True)
    (path / "derived").mkdir()
    print(f"Execution {run_id}: {path}", flush=True)
    (path / "git_head.txt").write_text(git("rev-parse", "HEAD"))
    (path / "git_status.txt").write_text(status)
    (path / "git_diff.patch").write_text(git("diff", "--binary", "HEAD"))
    manifest = {
        "id": run_id, "started_at": utcnow(), "branch": git("branch", "--show-current").strip(),
        "head": (path / "git_head.txt").read_text().strip(), "repository": git(
            "remote", "get-url", "origin").strip(),
        "evidence": "produced in this investigation", "version": args.version, "scope": args.scope,
        "test_sources": source_inventory(), "sample_sha256": sha256(SAMPLE_PATH),
        "launch_plan": [], "first_domain": args.domain,
    }
    commands = []
    env = os.environ.copy()
    for variable in ("PYTEST_ADDOPTS", "COVERAGE_PROCESS_START", "COVERAGE_FILE", "COVERAGE_RCFILE",
                     "BSN_BDD_NODEIDS", "BSN_BDD_ARTIFACTS", "BSN_BDD_OBSERVATIONS",
                     "BSN_BDD_HUB_PID", "BSN_BDD_MANAGING_ENACTOR"):
        env.pop(variable, None)
    env.update(ROS_DOMAIN_ID=str(args.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               RMW_IMPLEMENTATION="rmw_fastrtps_cpp", ROS_LOG_DIR=str(native / "ros"))
    dependencies(path / "environment.txt", env)

    config = None
    if args.coverage:
        manifest["coverage"] = {
            "tool": "coverage.py", "version": metadata.version("coverage"),
            "source": [f"{name}/{name}" for name in PACKAGES], "omit": coverage_evidence.OMIT,
            "startup": "coverage.process_startup via sitecustomize",
            "bootstrap_sha256": sha256(coverage_evidence.BOOTSTRAP / "sitecustomize.py"),
            "report_directory": "native/coverage",
        }
        config = coverage_evidence.write_config(path, [ROOT / directory
                                                for directory in manifest["coverage"]["source"]])

    def execute(argv, log, *, cwd=ROOT, command_env=env, timeout=60):
        entry = invoke(argv, cwd=cwd, env=command_env, log=log, timeout=timeout)
        commands.append(entry)
        write_json(path / "commands.json", commands)
        with (path / "execution.log").open("a", encoding="utf-8") as stream:
            stream.write(f"{entry['started_at']} {shlex.join(argv)}\n")
            stream.write(f"{entry['returncode']} ({entry['duration_s']:.3f} s) {log.relative_to(path)}\n")
        return entry["returncode"] == 0 and "interrupted" not in entry

    success = False
    raw_inputs = []
    try:
        write_json(path / "manifest.json", manifest)
        if args.scope != "packages":
            collected = execute([*PYTEST, "--collect-only", "-q", "steps"], native / "collect.log",
                                cwd=FEATURES)
            if not collected:
                return 1
            all_nodeids = collect_nodeids(native / "collect.log")
            if missing := wanted - set(all_nodeids):
                raise RuntimeError(f"Sample cases absent from native collection: {sorted(missing)}")
            supported = set(all_nodeids) if args.scope == "bdd" else wanted
            if invalid := set(args.nodeid) - supported:
                raise ValueError(f"Node IDs outside the requested scope: {sorted(invalid)}")
            manifest.update(native_collected=len(all_nodeids), sample_collected=len(wanted))
            write_json(path / "derived" / "selection.json", {
                "sample": sample, "other_nodeids": [nodeid for nodeid in all_nodeids if nodeid not in wanted],
            })
        if args.scope == "collect":
            success = True
            return 0

        if not execute([sys.executable, "-c",
                        "import socket; s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM); "
                        "s.bind(('127.0.0.1',0)); print(s.getsockname())"],
                       native / "dds-preflight.log"):
            return 1

        if args.scope == "packages":
            command_env = env
            coverage_output = native / "coverage"
            if config:
                command_env = coverage_evidence.environment(env, coverage_output, config, packages=True)
            success = execute([
                "colcon", "--log-base", str(native / "colcon-log"), "test", "--packages-select", *PACKAGES,
                "--test-result-base", str(native / "colcon-results"), "--return-code-on-test-failure",
                "--event-handlers", "console_cohesion+", "--pytest-args", " -rA",
                " -o", " junit_logging=all", *([" --no-cov"] if config else []),
            ], native / "colcon-test.log", command_env=command_env, timeout=1200)
            execute(["colcon", "test-result", "--all", "--verbose",
                     "--test-result-base", str(native / "colcon-results")],
                    native / "colcon-test-result.log")
            execute(["ros2", "daemon", "stop"], native / "daemon-stop.log")
            if config:
                evidence = coverage_evidence.inventory(ROOT, coverage_output)
                if evidence["profiles"]:
                    raw_inputs.append(coverage_output / "raw")
        else:
            launches = groups(sample, args.scenario, args.nodeid, args.individual,
                              all_nodeids if args.scope == "bdd" else None)
            manifest["launch_plan"] = [
                {"id": key, "steps": steps, "selected": selected, "expected": expected,
                 "enactor": args.scope == "bdd" and steps == MANAGING_FILE, "domain": domain}
                for domain, (key, steps, selected, expected) in enumerate(launches, start=args.domain)
            ]
            write_json(path / "manifest.json", manifest)
            success = bool(launches)
            for domain, (key, steps, selected, _) in enumerate(launches, start=args.domain):
                outer = f"test/{Path(steps).stem}_bdd.py"
                output = native / key
                output.mkdir()
                launch_env = dict(env, ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(output / "ros"))
                graph_log = output / "initial-graph.log"
                graph_ok = execute(["ros2", "node", "list", "--no-daemon", "--spin-time", "1"],
                                   graph_log, command_env=launch_env, timeout=10)
                if not graph_ok or any(line.startswith("/") for line in graph_log.read_text().splitlines()):
                    success = False
                    continue
                test_env = dict(launch_env, BSN_BDD_ARTIFACTS=str(output),
                                BSN_BDD_NODEIDS=json.dumps(selected))
                if args.scope == "bdd" and steps == MANAGING_FILE:
                    test_env["BSN_BDD_MANAGING_ENACTOR"] = "1"
                if config:
                    test_env = coverage_evidence.environment(test_env, output / "coverage", config)
                result = execute([
                    *PYTEST, "-s", "-vv", "-rA", "-o", "junit_logging=all",
                    "--junitxml", str(output / "junit.xml"), outer,
                ], output / "launch.log", cwd=FEATURES, command_env=test_env, timeout=660)
                success = result and success
                execute(["ros2", "daemon", "stop"], output / "daemon-stop.log", command_env=launch_env)
                if config:
                    coverage_output = output / "coverage"
                    evidence = coverage_evidence.inventory(ROOT, coverage_output)
                    if evidence["profiles"]:
                        raw = coverage_output / "raw"
                        raw_inputs.append(raw)
                        coverage_evidence.generate(coverage_output, config, [raw], execute)
        if config:
            coverage_output = native / "coverage"
            coverage_output.mkdir(exist_ok=True)
            coverage_ok = coverage_evidence.generate(coverage_output, config, raw_inputs, execute,
                                                     full=True) if raw_inputs else False
            manifest["coverage"].update(
                report_generated=coverage_ok,
                inputs=[str(raw.relative_to(path)) for raw in raw_inputs],
            )
            success = coverage_ok and success
        return 0 if success else 1
    finally:
        manifest.update(ended_at=utcnow(), commands_completed=len(commands), success=success)
        write_json(path / "manifest.json", manifest)
        write_json(path / "sha256.json", {
            str(file.relative_to(path)): sha256(file)
            for file in sorted(path.rglob("*")) if file.is_file() and file.name != "sha256.json"
        })


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--version", choices=("original", "revised"), required=True)
    parser.add_argument("--scope", choices=("collect", "sample", "bdd", "packages"), default="sample")
    parser.add_argument("--scenario", choices=tuple(json.loads(SAMPLE_PATH.read_text())), action="append")
    parser.add_argument("--nodeid", action="append", default=[])
    parser.add_argument("--individual", action="store_true")
    parser.add_argument("--coverage", action="store_true")
    parser.add_argument("--domain", type=int, default=117)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if not shutil.which("ros2"):
        parser.error("ros2 is unavailable")
    if args.scope != "sample" and (args.scenario or args.individual):
        parser.error("Scenario and individual sample selection require --scope sample")
    if args.nodeid and args.scope not in ("sample", "bdd"):
        parser.error("Node ID selection requires --scope sample or --scope bdd")
    if args.coverage and args.scope == "collect":
        parser.error("Coverage requires running tests")
    return run(args)


if __name__ == "__main__":
    sys.exit(main())
