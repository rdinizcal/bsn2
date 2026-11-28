"""Start coverage.py only in the instrumented entry points of this run."""

import os
import sys

if os.path.basename(sys.argv[0]) in os.getenv("BSN_COVERAGE_ENTRYPOINTS", "").split(":"):
    import coverage

    coverage.process_startup()
