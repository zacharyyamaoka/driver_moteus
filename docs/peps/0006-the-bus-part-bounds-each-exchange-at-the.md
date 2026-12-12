---
type: decision
id: "0006"
title: "The bus part bounds each exchange at the period's deadline, below moteus Transport.cycle"
package: driver_moteus
status: accepted
date: 2026-12-12
decided_by: Zach
supersedes:
superseded_by:
related: []
tags: [decision]
---

# 0006 · The bus part bounds each exchange at the period's deadline, below moteus Transport.cycle

## Context
robot_components' `ServoBusComponent` (its PEP 0011) drives every board on one adapter in ONE exchange per tick. Zach,
2026-12-12: "we basically never communciate directly to each servo." "You have a bus. you can always send a message toa
single servo on the bus by address by id basically.." moteus 1.0.0's `Transport.cycle` waits for every reply with no
bound (`driver_moteus_owner`'s WHY on BOARD_HZ), so one batched cycle would let one silent board stall all of them;
that is why the owner sends one query per board today.

## Options
- **Bound the exchange below `Transport.cycle` (chosen):** `bus_part.bounded_cycle` drives moteus's own
  `Transport(devices, routing_table)` one level down, one `TransportDevice.transaction` per adapter, cancelled at the
  period's deadline; moteus keeps the replies that arrived in each `Request.responses` when cancelled. Its frames,
  filters and routing are moteus's (`_command_to_frame`, `_make_response_filter`, `_get_devices_for_command`).
- `asyncio.wait_for(transport.cycle(...))`: loses every reply of the exchange on a timeout (kept only as the fallback
  for a transport that is neither).
- One query per board (the owner today): seven exchanges per tick, the per-servo shape the bus replaces.
- Our own routing over the fdcanusb: a second implementation of what moteus's Transport already does.

## Decision
`src/driver_moteus/bus_part.py`: `MoteusBusPart(name, channels, transport=...)` builds every channel's frame, judges
them on `QueryOnlyTransport` / `CommandGuardTransport`, sends them in one `bounded_cycle`, decodes by CAN id
(`feedback_from_result`). `SharedTwinBus` moved to `src/driver_moteus/twin_bus.py` (still importable from
`rack_acceptance`) with `cycle_until`, `silence(can_id)`, `cycles` and a once-per-exchange clock tick.

## Consequences
- Built on moteus==1.0.0 internals (the exact pin); a moteus bump re-runs `tests/test_bus_part.py`'s Transport tests.
- Proven on fakes and twins only: `test_moteus_transport_keeps_the_replies_that_arrived_before_the_deadline` (a fake
  `TransportDevice` under `moteus.Transport`, CAN 13 silent: 11 and 12 come back inside 20 ms, while
  `Transport.cycle` on the same frames times out). Not yet on an fdcanusb: the first metal slice must confirm the
  fdcanusb device's `transaction` keeps early replies on cancellation as its docstring says.
- Not in this slice: the board-ceiling check (`conf get`), gain scales, utilities.
