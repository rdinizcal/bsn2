"""Configure native coverage.py collection, reports and process inventories."""

import json
import os
import re
import sys
from pathlib import Path

BOOTSTRAP = Path(__file__).with_name("coverage_bootstrap")
NODE_EXECUTABLES = (
    "patient", "sensor", "emergency_detection", "logger", "system_monitor",
    "param_adapter", "enactor", "data_access", "reli_engine",
)
OMIT = ("*/test_components/*", "*/*_tests.py")
STARTED = re.compile(r"\[INFO\] \[([^\]]+)\]: process started with pid \[(\d+)\]")
DIED = re.compile(r"^\[ERROR\] \[([^\]]+)\]: process has died .*?exit code (-?\d+)", re.MULTILINE)
NODE_NAME = re.compile(r"^\[([^\]]+)\].*?\[\d+\.\d+\] \[([^\]]+)\]:", re.MULTILINE)


def write_config(output, sources):
    config = output / "coverage.ini"
    config.write_text(
        "[run]\nbranch = True\nparallel = True\nsigterm = True\nsource =\n    "
        + "\n    ".join(map(str, sources))
        + "\nomit =\n    " + "\n    ".join(OMIT)
        + "\n[report]\nshow_missing = True\nfail_under = 0\n",
        encoding="utf-8",
    )
    return config


def environment(env, output, config, packages=False):
    raw = output / "raw"
    raw.mkdir(parents=True)
    # colcon starts its per-package pytest with "python -m pytest". Production
    # launched through ROS entry points has one coverage file per node process.
    entrypoints = (*NODE_EXECUTABLES, "-m") if packages else NODE_EXECUTABLES
    pythonpath = os.pathsep.join(filter(None, (str(BOOTSTRAP), env.get("PYTHONPATH"))))
    return dict(env, PYTHONPATH=pythonpath, COVERAGE_PROCESS_START=str(config),
                COVERAGE_FILE=str(raw / "coverage.sqlite"),
                BSN_COVERAGE_ENTRYPOINTS=os.pathsep.join(entrypoints))


def launched_processes(log):
    errors = {name: int(code) for name, code in DIED.findall(log)}
    logger_names = {}
    for executable, name in NODE_NAME.findall(log):
        logger_names.setdefault(executable, set()).add(name)
    return {
        int(pid): {"process": name, "exit_code_if_error": errors.get(name),
                   "ros_loggers": sorted(logger_names.get(name, ()))}
        for name, pid in STARTED.findall(log)
    }


def inventory(root, output):
    """Read native databases through CoverageData and join process IDs to launch logs."""
    from coverage import CoverageData

    launch_log = output.parent / "launch.log"
    processes = launched_processes(launch_log.read_text(errors="replace")) if launch_log.exists() else {}
    for process in processes.values():
        process["profiles"] = []
    profiles = []
    for file in sorted((output / "raw").glob("coverage.sqlite.*")):
        # coverage's suffix ends in .<pid>.<random>, with arbitrary hostname.
        pid = int(file.name.rsplit(".", 2)[-2])
        data = CoverageData(basename=str(file))
        data.read()
        files = {}
        for name in sorted(data.measured_files()):
            relative = Path(name).resolve().relative_to(root).as_posix()
            files[relative] = sorted(data.lines(name) or [])
        profile = {"file": str(file.relative_to(output)), "pid": pid, "files": files,
                   "has_branch_data": data.has_arcs()}
        profiles.append(profile)
        if pid in processes:
            processes[pid]["profiles"].append(profile["file"])
    details = {
        "profiles": profiles, "launch_log": str(launch_log) if launch_log.exists() else None,
        "launch_processes": [{"pid": pid, **info} for pid, info in processes.items()],
        "missing_pids": [pid for pid, info in processes.items() if not info["profiles"]],
    }
    (output / "profiles.json").write_text(json.dumps(details, indent=2) + "\n")
    return details


def generate(output, config, raw_inputs, execute, full=False):
    """Generate reports with the native CLI. Inputs are retained by --keep."""
    coverage = [sys.executable, "-m", "coverage"]
    combined = output / "combined.sqlite"
    arguments = [f"--rcfile={config}", f"--data-file={combined}"]
    files = [file for source in raw_inputs
             for file in (sorted(source.glob("coverage.sqlite.*")) if source.is_dir() else [source])]
    if not files or not execute([*coverage, "combine", *arguments, "--keep", *map(str, files)],
                   output / "combine.log", timeout=120):
        return False
    success = execute([*coverage, "json", *arguments, "--pretty-print", "-o",
                       str(output / "report.json")], output / "json.log", timeout=120)
    if full:
        for action, options in (
            ("xml", ["-o", str(output / "report.xml")]),
            ("html", ["-d", str(output / "html")]),
            ("report", ["-m"]),
        ):
            success = execute([*coverage, action, *arguments, *options], output / f"{action}.log",
                              timeout=120) and success
    return success
