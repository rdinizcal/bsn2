"""Optional evidence for BDD assertions and pytest outcomes."""

import json
import os
import threading
from datetime import datetime, timezone
from pathlib import Path

_write_lock = threading.Lock()


def observe(kind, **data):
    path = os.getenv("BSN_BDD_OBSERVATIONS")
    if not path:
        return
    record = {
        "at": datetime.now(timezone.utc).isoformat(),
        "test": os.getenv("PYTEST_CURRENT_TEST"),
        "kind": kind,
        **data,
    }
    with _write_lock, Path(path).open("a", encoding="utf-8") as output:
        output.write(json.dumps(record) + "\n")
