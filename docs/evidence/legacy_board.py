"""pytest plugin: run the gap tests on the LIFTED twin's controller (model.MoteusDigitalTwin, as bam_sim's
MoteusTwinHardware drives it): no limits, fault always 0, mode 0 stopped / 10 commanded. The board's config table,
conf_set and set_environment stay available, so a red test is red because of controller behaviour, not a missing call."""
import math
from driver_moteus import board as board_module
from driver_moteus.model import MoteusDigitalTwin
from driver_moteus.types import MoteusCommand, MoteusFeedback, MoteusPidConfig
from driver_moteus.config import PID_KEYS

def legacy_command(self, command):
    self._legacy_cmd = command

def legacy_stop(self):
    self._legacy_cmd = None
    self._legacy = None

def legacy_tick(self, position, velocity):
    cmd = getattr(self, "_legacy_cmd", None)
    if cmd is None:
        self.status.mode, self.status.fault = 0, 0
        return board_module.BoardTick(0.0, 0, 0, None, None)
    if getattr(self, "_legacy", None) is None:
        pid = MoteusPidConfig(**{n: float(self.conf[k]) for n, k in PID_KEYS.items()})
        self._legacy = MoteusDigitalTwin(pid)
    stripped = MoteusCommand.combined(position_rad=cmd.position_rad, velocity_rad_s=cmd.velocity_rad_s,
        feedforward_torque_nm=cmd.feedforward_torque_nm, kp_scale=cmd.kp_scale, kd_scale=cmd.kd_scale,
        ilimit_scale=cmd.ilimit_scale, maximum_torque_nm=cmd.maximum_torque_nm, watchdog_timeout_s=cmd.watchdog_timeout_s)
    if getattr(self, "_legacy_latched", None) is not cmd:
        self._legacy.set_command(stripped); self._legacy_latched = cmd
    out = self._legacy.step(MoteusFeedback(position_rad=position, velocity_rad_s=velocity), self.config.period_s)
    self.status.mode, self.status.fault = 10, 0
    return board_module.BoardTick(out.requested_torque_nm, 10, 0, None, None)

def pytest_configure(config):
    board_module.MoteusBoard.command = legacy_command
    board_module.MoteusBoard.stop = legacy_stop
    board_module.MoteusBoard.tick = legacy_tick
