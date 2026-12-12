# Install, and the pilot C1 application

```mermaid
flowchart LR
  pip["pip install driver-moteus<br/>from git"] --> wheel["one wheel:<br/>driver_moteus + bam_pilot_cell_acceptance"]
  wheel --> gate["python -m bam_pilot_cell_acceptance gate C1<br/>measures all devices, five fault controls"]
```

Moved here from the README (Zach, 2026-12-11: "really slim it
down... most of the stuff should be in the documentation").

```bash
pip install "driver-moteus @ git+https://github.com/zacharyyamaoka/driver_moteus"
```
The same wheel includes the pilot C1 simulation application. Run `python -m bam_pilot_cell_acceptance gate C1`
in the existing pilot environment to measure all devices and exercise the five fault controls.
The historical command `python -m driver_moteus.pilot_cell_acceptance gate C1` uses the same implementation.
[Recorder and pilot environment](https://github.com/zacharyyamaoka/driver_moteus/blob/bcbe51c2b099e4b40ef719197b2d0e2d9a3c073f/tools/record_pilot_cell_acceptance.py) · [Application boundary](https://github.com/zacharyyamaoka/driver_moteus/blob/bcbe51c2b099e4b40ef719197b2d0e2d9a3c073f/docs/peps/0004-keep-the-pilot-cell-acceptance-application-above-the.md)
