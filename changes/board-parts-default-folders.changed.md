With `DRIVER_MOTEUS_HARDWARE_FOLDERS` unset, a bare `lk start usb:1209:2323:<serial>` reads the newest export of each
hardware in `~/.local/share/io-diagnostics/hardware` (read-only) instead of coming up with bus-only configs; the variable
still overrides it.
