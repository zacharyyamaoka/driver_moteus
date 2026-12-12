The fdcanusb deployment publishes each board's part-derived `MoteusConfig` on its retained `current_config`, as
`part.*` in `header.meta` (`part.id`, `part.ids`, `part.max_current_a`, `part.max_voltage_v`,
`part.rotor_to_output_ratio`), or `part.error` saying why the parts could not fill it, so RobotDx and Foxglove can show it.
