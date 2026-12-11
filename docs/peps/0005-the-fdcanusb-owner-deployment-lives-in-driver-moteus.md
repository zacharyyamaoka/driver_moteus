---
type: decision
id: "0005"
title: "The fdcanusb owner deployment lives in driver_moteus_owner beside the driver, not in driver_moteus"
package: driver_moteus
status: accepted
date: 2026-12-11
decided_by: Claude (agent call, under Zach's standing boundary)
supersedes:
superseded_by:
related: ["[[0004-keep-the-pilot-cell-acceptance-application-above-the]]"]
tags: [decision]
---

# 0005 · The fdcanusb owner deployment lives in driver_moteus_owner beside the driver, not in driver_moteus

## Context

RobotDx (io-diagnostics PEP 0014) reads every part under a plugged fdcanusb through like_keras: one owner process per
adapter serves a deployment of the adapter row (`self`, CanBusComponent over FdcanusbPart) and one ServoComponent per
answering board, attachable at `$XDG_RUNTIME_DIR/like_keras/<device key>.sock`. Zach (2026-12-11, relayed by the
RobotDx coordinator): "everything reaches RobotDx via like_keras; the owner deployment IS the layout". The coordinator
asked for it as `driver_moteus.owner`.

Two rulers in this repo forbid that module path: `tests/test_d3_like_keras.py` (no driver module imports like_keras)
and `tests/test_pilot_application_boundary.py` (no driver module imports like_keras or robot_components, even inside a
function). Both carry Zach's 2026-12-10 rule: like_keras sits ABOVE the driver; the driver never imports it.

## Options

- **`driver_moteus/owner.py` with the rulers relaxed for it**: the name asked for, but it changes two acceptance rulers
  to admit the very import they exist to refuse.
- **A package in robot_components or io-diagnostics**: puts moteus knowledge (the shared transport, the adapter's
  text lines through moteus 1.0.0's device) in a package that must not know moteus.
- **`driver_moteus_owner`, a sibling package in the same wheel** (chosen): the precedent of `bam_pilot_cell_acceptance`
  ([[0004-keep-the-pilot-cell-acceptance-application-above-the]]): the application above the driver ships beside it.

## Decision

`src/driver_moteus_owner/__init__.py` (`adapter_system`, `adapter_deployment`, `SharedAdapter`, `serve`, `main`) and
`python -m driver_moteus_owner <serial>`. The driver side it builds on stays in the driver: `driver_moteus.layout`
(`layout`, `board_part`), which imports no framework.

## Consequences

- Both rulers stay unchanged and green; `import driver_moteus` still loads no like_keras.
- Callers name `driver_moteus_owner:adapter_deployment` and `python -m driver_moteus_owner`, not `driver_moteus.owner`.
- The owner runs where like_keras, robot_components and robot_drivers are installed (robot_components' environment,
  `PYTHONPATH=<driver_moteus>/src`).
