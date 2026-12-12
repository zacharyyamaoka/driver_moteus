# Run the tests

```mermaid
flowchart LR
  wrapper["no_device_run.py<br/>device-free wrapper"] --> uv["uv run --group dev pytest -q tests"]
  uv --> twin["twin tests: always run"]
  uv --> real["real-board halves<br/>test_conformance, test_d1_vendor_tool"]
  real -->|"DRIVER_MOTEUS_REAL=1 only"| board[(moteus board)]
```

Moved here from the README (Zach, 2026-12-11: "really slim it
down... most of the stuff should be in the documentation").

```bash
env -u VIRTUAL_ENV /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- uv run --project /home/bam/driver_moteus --group dev pytest -q /home/bam/driver_moteus/tests
```

The real-board halves (`tests/test_conformance.py`, `tests/test_d1_vendor_tool.py`) are skipped unless `DRIVER_MOTEUS_REAL=1` (see their docstrings).
Where the lifted code came from: [provenance](../provenance.md).
