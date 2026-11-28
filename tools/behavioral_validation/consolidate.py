"""Generate the consolidated CSV, JSON and LaTeX tables from completed runs."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from xml.etree import ElementTree

from coverage_evidence import launched_processes
from run_ros2 import SAMPLE_PATH, sha256, utcnow, write_json
from summarize_junit import native_outcome, results


def read_run(directory):
    path = directory / "manifest.json"
    manifest = json.loads(path.read_text())
    hashes = json.loads((directory / "sha256.json").read_text())
    mismatches = [name for name, digest in hashes.items()
                  if not (directory / name).is_file() or sha256(directory / name) != digest]
    if mismatches:
        raise ValueError(f"Evidence hashes do not match for {directory}: {mismatches}")
    return manifest


def counts(rows):
    return dict(sorted(Counter(row["outcome"] for row in rows).items()))


def get_package_cases(run, manifest):
    rows = []
    for file in sorted((run / "native/colcon-results").glob("*/pytest.xml")):
        for case in ElementTree.parse(file).iter("testcase"):
            status, message = native_outcome([case], None)
            rows.append({"run": manifest["id"], "package": file.parent.name, "outcome": status,
                         "classname": case.get("classname"), "case": case.get("name"),
                         "duration_s": float(case.get("time", 0)), "message": message,
                         "junit": file.relative_to(run).as_posix()})
    return rows


def get_coverage(run, manifest, scope):
    directory = "native" if scope == "union" else manifest["coverage"]["report_directory"]
    report = run / directory / "report.json"
    data = json.loads(report.read_text())
    fields = data["totals"]
    profiles = list(run.glob("native/**/profiles.json"))
    missing = 0
    datasets = 0
    launched = 0
    for inventory in profiles:
        data_profiles = json.loads(inventory.read_text())["profiles"]
        datasets += len(data_profiles)
        log = inventory.parents[1] / "launch.log"
        if log.is_file():
            processes = launched_processes(log.read_text(errors="replace"))
            launched += len(processes)
            missing += len(set(processes) - {profile["pid"] for profile in data_profiles})
    return {
        "scope": scope, "run": manifest["id"], "head": manifest["head"],
        "fields": "totals.covered_lines, totals.num_statements, totals.covered_branches, totals.num_branches",
        "tool_version": data["meta"]["version"], "files": len(data["files"]),
        "covered_lines": fields["covered_lines"], "num_statements": fields["num_statements"],
        "covered_branches": fields["covered_branches"], "num_branches": fields["num_branches"],
        "line_percent": 100 * fields["covered_lines"] / fields["num_statements"],
        "branch_percent": 100 * fields["covered_branches"] / fields["num_branches"],
        "process_profiles": datasets if profiles else None, "launch_pids": launched if launched else None,
        "missing_launch_pids": missing if launched else None,
        "runner_success": manifest["success"], "native_report": report.as_posix(),
        "native_report_sha256": sha256(report),
    }


def get_source_scope(run, manifest):
    configuration = manifest["coverage"]
    native = run / configuration["report_directory"] / "report.json"
    files = json.loads(native.read_text())["files"]
    production = tuple(f"{name}/" for name in configuration["source"])
    packages = tuple(f"{name.split('/')[0]}/" for name in production)
    rows = []
    for file, digest in sorted(manifest["test_sources"].items()):
        if not file.endswith(".py") or not file.startswith((*packages, "features/")):
            continue
        fields = files.get(file, {}).get("summary")
        if fields is not None:
            scope = "included"
        elif file.startswith(production):
            scope = "omitted from the production roots by coverage configuration"
        else:
            scope = "outside the configured production roots"
        rows.append({"file": file, "scope": scope, "sha256": digest,
                     "num_statements": fields["num_statements"] if fields else None,
                     "num_branches": fields["num_branches"] if fields else None})
    return rows


def csv_file(file, rows):
    if not rows:
        return
    with file.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def latex(path, sample, behavior, coverage):
    lines = [
        "% Tabelas para inserir no texto principal. As contagens vêm dos relatórios nativos.",
        r"\begin{tabular}{llrrrrr}", r"\hline",
        r"BDD & Contrato & Casos & Original & Revisado & Repetição & Instrumentado \\", r"\hline",
    ]
    for bdd, entry in sample.items():
        cells = []
        for name in ("original", "revised", "retry", "sample"):
            observed = counts(row for row in behavior[name] if row["bdd"] == bdd)
            order = [f"{number} {outcome}" for outcome, number in observed.items()]
            cells.append(", ".join(order) or "--")
        lines.append(" & ".join([bdd, entry["contract"], str(len(entry["cases"])), *cells]) + r" \\")
    lines.extend([r"\hline", r"\end{tabular}", "", r"\bigskip", "", r"\begin{tabular}{lrr}",
                  r"\hline", r"Escopo & Linhas & Ramos \\", r"\hline"])
    labels = {"sample": "Amostra BDD", "bdd": "Suíte BDD", "packages": "Testes de pacotes", "union": "União"}
    for row in coverage:
        line_pct = f"{row['line_percent']:.2f}".replace(".", "{,}")
        branch_pct = f"{row['branch_percent']:.2f}".replace(".", "{,}")
        lines.append(
            f"{labels[row['scope']]} & {row['covered_lines']}/{row['num_statements']} "
            f"({line_pct}\\%) & {row['covered_branches']}/{row['num_branches']} ({branch_pct}\\%)" + r" \\"
        )
    lines.extend([r"\hline", r"\end{tabular}"])
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    labels = ("original", "revised", "retry", "sample", "bdd", "packages", "union")
    for label in labels:
        parser.add_argument(f"--{label}", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    paths = {label: getattr(args, label) for label in labels}
    manifests = {label: read_run(path) for label, path in paths.items()}
    behavior = {label: results(paths[label]) for label in labels[:5]}
    package = get_package_cases(paths["packages"], manifests["packages"])
    coverage = [get_coverage(paths[label], manifests[label], label)
                for label in ("sample", "bdd", "packages", "union")]
    sample = json.loads(SAMPLE_PATH.read_text())
    args.output.mkdir(parents=True)
    csv_file(args.output / "bdd_cases.csv", [
        {"scope": label, **row} for label, rows in behavior.items() for row in rows
    ])
    csv_file(args.output / "package_cases.csv", package)
    csv_file(args.output / "coverage.csv", coverage)
    csv_file(args.output / "coverage_scope.csv", get_source_scope(paths["sample"], manifests["sample"]))
    write_json(args.output / "results.json", {
        "kind": "derived from completed native artifacts", "generated_at": utcnow(),
        "script_sha256": sha256(Path(__file__)), "case_parser_sha256": sha256(Path(__file__).with_name("summarize_junit.py")),
        "runs": {label: {"path": paths[label].as_posix(), "id": manifests[label]["id"],
                         "manifest_sha256": sha256(paths[label] / "manifest.json")} for label in labels},
        "behavior": {label: {"outcomes": counts(rows),
                             "native_outcomes": dict(sorted(Counter(row["native_outcome"] for row in rows).items())),
                             "per_contract": {bdd: counts(row for row in rows if row["bdd"] == bdd)
                                              for bdd in sample}} for label, rows in behavior.items()},
        "packages": {"total": len(package), "outcomes": counts(package)},
        "coverage": coverage,
        "coverage_formula": "100 times the native covered count divided by the native denominator",
    })
    latex(args.output / "tables.tex", sample, behavior, coverage)


if __name__ == "__main__":
    main()
