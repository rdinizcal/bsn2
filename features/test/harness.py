"""Shared helpers for the launch_testing files under test/. Each test_*_bdd.py launches its own stack, waits for
the lifecycle nodes to be 'active', then runs ../steps/test_*.py as a pytest subprocess. A plain module (not an
installed package): pytest puts this directory on sys.path, so `import harness` works without setup.py."""

import json
import os
from pathlib import Path
import subprocess
import sys
import time

# The package root: the features/ directory itself (specs at the top level, steps in steps/, harnesses in test/).
FEATURES_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def wait_for_lifecycle_active(node_names, timeout_s=60.0):
    """Poll `ros2 lifecycle get <name>` for each name until all report 'active' or `timeout_s` elapses.
    Returns the set still not active (empty on success) instead of raising. 60s, not 30s: each poll
    spawns a subprocess, and back-to-back suites can outrun 30s under contention."""
    deadline = time.monotonic() + timeout_s
    pending = set(node_names)
    while pending and time.monotonic() < deadline:
        for name in list(pending):
            try:
                result = subprocess.run(
                    ["ros2", "lifecycle", "get", name],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    timeout=5,
                )
            except subprocess.TimeoutExpired:
                # Slow service call, not a dead node - retry.
                continue
            if result.stdout.decode().strip().startswith("active"):
                pending.discard(name)
                if os.environ.get("BSN_BDD_ARTIFACTS"):
                    print(f"Lifecycle {name}: {result.stdout.decode().strip()}", flush=True)
        if pending:
            time.sleep(1)
    return pending


def nodes_online(*node_names):
    """Names (without leading '/') still missing from `ros2 node list`."""
    result = subprocess.run(
        ["ros2", "node", "list"], stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=10
    )
    if os.environ.get("BSN_BDD_ARTIFACTS"):
        print(f"ros2 node list ({result.returncode}):\n{result.stdout.decode()}{result.stderr.decode()}", flush=True)
    node_list = result.stdout.decode("utf-8").splitlines()
    return [name for name in node_names if f"/{name}" not in node_list]


def wait_for_topic_subscribers(topic_names, timeout_s=30.0):
    """Poll `ros2 topic info <name>` for each name until all report a subscriber, or `timeout_s` elapses.
    A node being 'active' doesn't mean adaptation_handler's async EffectorRegister registration finished,
    so topology checks on `reconfigure_<node>` race without this wait. Returns the topics still lacking one."""
    deadline = time.time() + timeout_s
    pending = set(topic_names)
    while pending and time.time() < deadline:
        for topic in list(pending):
            try:
                result = subprocess.run(
                    ["ros2", "topic", "info", topic],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    timeout=5,
                )
            except subprocess.TimeoutExpired:
                continue
            for line in result.stdout.decode().splitlines():
                if line.startswith("Subscription count:"):
                    if int(line.split(":", 1)[1].strip()) > 0:
                        pending.discard(topic)
                    break
        if pending:
            time.sleep(0.5)
    return pending


def selected_steps(relative_test_path):
    """Use pytest node IDs verbatim, including spaces in example parameters."""
    selected = json.loads(os.getenv("BSN_BDD_NODEIDS", "[]"))
    if not isinstance(selected, list) or any(
        not isinstance(nodeid, str) or nodeid.split("::", 1)[0] != relative_test_path
        for nodeid in selected
    ):
        raise ValueError(f"Expected a JSON list of pytest node IDs for {relative_test_path}")
    return selected or [relative_test_path]


def run_bdd_steps(relative_test_path, proc_info=None):
    """Run inner pytest with optional per-launch JUnit, logs and case selection."""
    env = dict(os.environ)
    # colcon's `--pytest-args` sets PYTEST_ADDOPTS on the outer pytest; left in place it leaks into this
    # inner run and is applied relative to the wrong cwd (e.g. collecting a path that doesn't exist here).
    env.pop("PYTEST_ADDOPTS", None)
    if proc_info is not None:
        env["BSN_BDD_HUB_PID"] = str(proc_info["emergency_detection"].pid)
    cmd = [sys.executable, "-m", "pytest", "-vv", *selected_steps(relative_test_path)]
    if not env.get("BSN_BDD_ARTIFACTS"):
        return subprocess.run(cmd, cwd=FEATURES_DIR, env=env)

    output = Path(env["BSN_BDD_ARTIFACTS"]).resolve()
    inner = output / "inner"
    inner.mkdir()
    env["BSN_BDD_OBSERVATIONS"] = str(inner / "observations.jsonl")
    cmd.extend([
        "-rA", "--show-capture=all", "-o", "junit_logging=all",
        "--junitxml", str(inner / "junit.xml"),
    ])
    (inner / "command.json").write_text(json.dumps({
        "argv": cmd, "cwd": FEATURES_DIR, "hub_pid": env.get("BSN_BDD_HUB_PID"),
    }, indent=2) + "\n")
    started = time.monotonic()
    with (inner / "stdout.log").open("wb") as stdout, (inner / "stderr.log").open("wb") as stderr:
        try:
            result = subprocess.run(cmd, cwd=FEATURES_DIR, env=env, stdout=stdout,
                                    stderr=stderr, timeout=600)
        except subprocess.TimeoutExpired:
            (inner / "status.json").write_text(json.dumps({
                "timeout": True, "duration_s": time.monotonic() - started,
            }) + "\n")
            raise
    (inner / "status.json").write_text(json.dumps({
        "returncode": result.returncode, "duration_s": time.monotonic() - started,
    }) + "\n")
    print(f"Inner pytest exited {result.returncode}; evidence in {inner}", flush=True)
    return result
