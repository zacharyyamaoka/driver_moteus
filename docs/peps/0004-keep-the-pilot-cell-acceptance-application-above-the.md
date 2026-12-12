---
type: decision
id: "0004"
title: "Keep the pilot cell acceptance application above the servo driver"
package: driver_moteus
status: proposed
date: 2026-12-11
decided_by: Codex
supersedes:
superseded_by:
related: []
tags: [decision]
---

# 0004 · Keep the pilot cell acceptance application above the servo driver

## Context

The pilot C1 test puts 18 devices on one like_keras Deployment. Its users already receive the application
with the driver wheel. The servo itself works independently of like_keras.

```mermaid
flowchart LR
  recorder[robot_skills recorder bridge] --> app[bam_pilot_cell_acceptance]
  legacy[driver_moteus.pilot_cell_acceptance] --> app
  app --> servo[driver_moteus servo and firmware twin]
  app --> components[robot_components and like_keras]
```

## Options

Moving the application into the pilot deployment would give that checkout responsibility for delivery.
Its manifest currently sets `package = false`. Existing callers can read the deployment's inventory from
Git and run C1 even when that folder is absent from the checked-out working tree. A future move would
need a way to deliver the application to those callers.

## Decision

The current implementation ships both Python namespaces in the same wheel. The recorder calls the
application directly. The historical Python import and module CLI forward to it so existing
environments keep their entry points and dependencies. The [import boundary test](https://github.com/zacharyyamaoka/driver_moteus/blob/bcbe51c2b099e4b40ef719197b2d0e2d9a3c073f/tests/test_pilot_application_boundary.py)
checks each servo runtime module, including imports inside functions and imports through the historical entry point.
