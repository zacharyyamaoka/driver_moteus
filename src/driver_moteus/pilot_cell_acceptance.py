"""Compatibility entry point for the pilot cell application shipped with driver-moteus.

Existing Python callers and ``python -m driver_moteus.pilot_cell_acceptance`` use the same
implementation as ``python -m bam_pilot_cell_acceptance``. Servo runtime modules do not use this entry point.
"""

from bam_pilot_cell_acceptance import (
    BAM_DEV_PKGS, BOARDS, CHNSPEC_RECORD, CONTROLS, DEPLOYMENT, DRIVER_IDENTITY, DRIVER_REPOS, GATE,
    HOME, HZ, PILOT, RECEIPT_SCHEMA, REV, RUN_S, SIDE_SERIAL_RECORD, DeviceOfRecord, FiveBarTwinAcceptance,
    PilotCellTwinAcceptance, add_driver_sources, c1_status, read_arm, read_record, repo_shas,
)
from bam_pilot_cell_acceptance import main as _application_main


def main(argv: list[str] | None = None) -> int:
    return _application_main(argv, prog="python -m driver_moteus.pilot_cell_acceptance")


if __name__ == "__main__":
    raise SystemExit(main())
