The fdcanusb deployment no longer fills a joint's `MoteusConfig` with the board's own current limit when the motor it
drives states only a ratio (the rack's CAN 15, `steadywin-gim-unidentified`): that board keeps the bus-only config and
its error says the motor states no `max_phase_current`.
