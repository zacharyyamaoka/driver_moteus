"""Each board's ``MoteusConfig`` in the fdcanusb's deployment, filled from its robotparts parts.

    from driver_moteus_owner.board_parts import board_configs
    configs = board_configs("272813EF", (11, 14), hardware_folders=(rack,))
    configs[14].config            # MoteusConfig(fdcanusb="272813EF", max_current_a=..., max_voltage_v=..., ...)
    configs[14].part_ids          # ("mjbots-moteus-c1", "steadywin-gim4305-10")
    configs[11].error             # "" when the parts filled it, else why not (the config is then the bus's alone)

The chain (Zach, 2026-12-11, robotparts docs/explanation/part-to-component.md): the board's model id -> its robotparts
part (+ the motor and gearbox wired to it, when known) -> ``MoteusConfig.from_part(...)``, with the adapter's serial
applied on top. WHERE the ids come from: a robot_msgs hardware folder (hwc/1) whose ``bus`` is this adapter names, per
CAN id, the parts the joint is built from (``PartUse`` driver / motor / gearbox). WHY the folder and not the scan (Zach,
2026-12-12: "the simplest would be for us to just know ahead of time which servos are on what bus. that is important
hardware information"): the read-only scan learns only that an id answers and its uuid.

A board whose parts cannot fill its config gets a ``BoardConfig`` with ``error`` set and the bus-only config
(``MoteusConfig(fdcanusb=serial)``), never a guess. WHY bus-only and not "the board's part alone" when a named motor
fails: the board's own limit is higher than the joint's (a c1's 20 A against the motor's), and a config that reads as
the joint's but is not would be wrong silently. WHY an error value and not a raise: the deployment reads every board
read-only and RobotDx needs all of them, so one unsourced part must not take the adapter's rows down
(``strict=True`` raises ``PartConfigError`` instead, for a script that needs the config).

The config is held by the board part and published, never applied: each board's ``current_config`` carries it (or why
not) as ``part.*`` in ``header.meta`` (``BoardConfig.meta``). Nothing here writes to a board (applying is
``apply_config``, explicit).
"""

from __future__ import annotations

import os
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from driver_moteus.config import MoteusConfig

#: The roles whose parts fill a board's config, in the order from_part reads them. WHY not encoder / sensor: neither
#: bounds the board's current, voltage or reduction.
CONFIG_ROLES = ("driver", "motor", "gearbox")

#: Hardware folders for the deployment when none are passed, os.pathsep-separated. WHY an environment variable: the
#: per-device ``lk`` unit calls ``launch.deployment(device)`` with no options of its own.
FOLDERS_ENV = "DRIVER_MOTEUS_HARDWARE_FOLDERS"

#: Where io-diagnostics / RobotDx keep their exported hardware folders (``<name>@<sha>/<name>`` beside an
#: ``EXPORTED.json`` stamp, io-monitor PEP 0009), read here, never written. The default when ``FOLDERS_ENV`` is unset.
IO_DIAGNOSTICS_HARDWARE = Path.home() / ".local/share/io-diagnostics/hardware"

#: The ``header.meta`` keys a board's published ``current_config`` carries its part-derived config under, as the D405
#: carries ``part.id`` / ``part.frame_rate_max`` (driver_realsense idle.py). Values are strings (Header.meta).
META_FIELDS = ("max_current_a", "max_voltage_v", "rotor_to_output_ratio")


class PartConfigError(ValueError):
    """A board's robotparts parts cannot fill its MoteusConfig (no model id, an unknown id, nothing stated, a unit the
    driver cannot read); the message names the board and the part."""


@dataclass(frozen=True)
class BoardConfig:
    """``config``: what the board part holds; ``part_ids``: the parts it was (to be) filled from, board first;
    ``error``: "" when they filled it, else why not (and ``config`` is the bus's alone)."""

    config: MoteusConfig
    part_ids: tuple[str, ...] = ()
    error: str = ""

    def meta(self) -> dict[str, str]:
        """The ``header.meta`` entries a board's ``current_config`` publishes (``part.*``): ``part.id`` the board's part
        ("" when the parts did not fill the config, the D405's convention), ``part.ids`` every part tried (board first,
        comma-joined), each stated ``MoteusConfig`` limit in the board's units, and ``part.error`` ("" or why not).

        WHY in the header of the config the board already publishes, never a port of its own (Zach, 2026-12-12 goal:
        RobotDx and Foxglove show the part-derived config): ServoConfig's fields are the board's own read (its
        ``conf get`` ceilings, in SI), and the part-derived config is a different thing in the board's units, so it
        rides beside them as the camera's part limits do; a reader needs no new topic."""

        meta = {"part.id": self.part_ids[0] if self.part_ids and not self.error else "",
                "part.ids": ",".join(self.part_ids), "part.error": self.error}
        if not self.error:
            meta.update({f"part.{name}": f"{getattr(self.config, name):g}" for name in META_FIELDS
                         if getattr(self.config, name) is not None})
        return meta


def folders_from_env(environ: Mapping[str, str] | None = None) -> tuple[Path, ...]:
    """``$DRIVER_MOTEUS_HARDWARE_FOLDERS`` when set (even to one folder), else ``exported_hardware_folders()``.

    WHY a default at all (2026-12-12): a bare ``lk start usb:1209:2323:272813EF`` (RobotDx's Start, a udev hand-over)
    passes no environment, so every board came up bus-only although RobotDx already keeps the folders that wire this
    adapter's CAN ids to their parts. ``wired_parts`` keeps only the folders whose ``bus`` is this adapter's, so the
    whole store is a safe default; the variable still overrides it (a test rig, a folder not exported yet)."""

    environ = environ if environ is not None else os.environ
    if FOLDERS_ENV in environ:
        return tuple(Path(item) for item in environ[FOLDERS_ENV].split(os.pathsep) if item.strip())
    return exported_hardware_folders()


def exported_hardware_folders(root: Path | None = None) -> tuple[Path, ...]:
    """The newest export of each hardware in io-diagnostics' store (``IO_DIAGNOSTICS_HARDWARE``): per ``<name>``, the
    ``<name>@<sha>/<name>`` whose ``EXPORTED.json`` has the latest ``exported_at``. () when there is no store.

    WHY the newest per name, not every export: the store keeps older exports of one hardware (one_dof_test_rack at three
    shas), and two of them wiring a CAN id to different parts would be a clash (``wired_parts`` then drops the id)."""

    import json

    root = root if root is not None else IO_DIAGNOSTICS_HARDWARE
    newest: dict[str, tuple[str, Path]] = {}
    try:
        exports = sorted(root.iterdir())
    except OSError:
        return ()
    for export in exports:
        name = export.name.partition("@")[0]
        folder = export / name
        try:
            stamp = json.loads((export / "EXPORTED.json").read_text())
        except (OSError, ValueError):
            continue  # WHY skip: not an export (no stamp), or one mid-write; never a crash of the deployment
        if not folder.is_dir():
            continue
        at = str(stamp.get("exported_at") or "")
        if name not in newest or at > newest[name][0]:
            newest[name] = (at, folder)
    return tuple(folder for _, folder in sorted(newest.values(), key=lambda item: str(item[1])))


def wired_parts(serial: str, folders: Iterable[Path]) -> tuple[dict[int, tuple[str, ...]], dict[int, str], list[str]]:
    """``({CAN id: part ids}, {CAN id: uuid prefix}, problems)`` the folders put on fdcanusb ``serial``'s bus. A folder
    that does not load is a problem, never a crash; two folders that wire one CAN id to different parts are a problem
    on that id (it is then left out: which joint it is, nobody can say)."""

    from robot_msgs.control.hardware_folder import load_hardware_folder

    wired: dict[int, tuple[str, ...]] = {}
    uuids: dict[int, str] = {}
    problems: list[str] = []
    clashing: set[int] = set()
    for folder in folders:
        try:
            hardware = load_hardware_folder(folder).flat()
        except Exception as error:  # noqa: BLE001 - one bad folder is a problem line, never the deployment's crash
            problems.append(f"hardware folder {folder} did not load: {type(error).__name__}: {error}")
            continue
        if hardware.bus.lower() != f"fdcanusb:{serial}".lower():
            continue
        for component in hardware.components:
            ids = tuple(use.part_id for role in CONFIG_ROLES for use in component.parts if use.role == role)
            if not ids:
                continue
            if component.can_id in wired and wired[component.can_id] != ids:
                clashing.add(component.can_id)
                problems.append(f"CAN {component.can_id}: hardware folders disagree on its parts "
                                f"({', '.join(wired[component.can_id])} against {', '.join(ids)})")
            wired[component.can_id] = ids
            prefix = str((component.identity or {}).get("uuid_prefix") or "")
            if prefix:
                uuids[component.can_id] = prefix
    for can_id in clashing:
        wired.pop(can_id, None)
    return wired, uuids, problems


def robotparts_get(part_id: str) -> Any:
    """robotparts' own lookup (``robotparts.v2.get``). WHY lazily: robotparts is not a dependency of this wheel (it
    loads the driver, never the reverse); a deployment without it says so per board."""

    try:
        from robotparts import v2
    except ImportError as error:
        raise PartConfigError(f"robotparts is not installed here ({error}); cannot look up {part_id}") from error
    return v2.get(part_id)


def board_config(serial: str, can_id: int, part_ids: Sequence[str],
                 get_part: Callable[[str], Any] = robotparts_get) -> MoteusConfig:
    """``MoteusConfig.from_part(*parts, fdcanusb=serial)`` for the board at ``can_id``, or ``PartConfigError``.

    It must state the board's current and voltage limits: a config without them is not filled from the parts."""

    where = f"CAN {can_id} on fdcanusb {serial}"
    if not part_ids:
        raise PartConfigError(f"{where}: no board model id (no hardware folder names this board's parts)")
    parts = []
    for part_id in part_ids:
        try:
            parts.append(get_part(part_id))
        except KeyError as error:
            raise PartConfigError(f"{where}: {part_id} is not a robotparts part ({error.args[0] if error.args else ''})"
                                  ) from error
    try:
        # WHY fdcanusb=serial here: the bus-level adapter is this deployment's, never a part's
        config = MoteusConfig.from_part(*parts, fdcanusb=serial)
    except (TypeError, ValueError) as error:
        raise PartConfigError(f"{where}: {', '.join(part_ids)} cannot fill a MoteusConfig: {error}") from error
    # WHY every part must state something, not only the sum: min() over what is stated would let a silent motor fall
    # back to the board's own (higher) current limit, a config that reads as the joint's and is not
    silent = [(part_id, part) for part_id, part in zip(part_ids, parts)
              if MoteusConfig.from_part(part) == MoteusConfig()]
    missing = [name for name, value in (("max_current_a", config.max_current_a),
                                        ("max_voltage_v", config.max_voltage_v)) if value is None]
    if silent or missing:
        named = silent or list(zip(part_ids, parts))
        stated = "; ".join(f"{part_id}: datasheet "
                           f"{'none' if getattr(part, 'datasheet', None) is None else 'present'}, parameter_mapping "
                           f"{dict(getattr(part, 'parameter_mapping', None) or {})}" for part_id, part in named)
        what = ("max_phase_current, voltage_max or gear_ratio" if silent else
                " or ".join({"max_current_a": "max_phase_current", "max_voltage_v": "voltage_max"}[m] for m in missing))
        raise PartConfigError(f"{where}: {', '.join(part_id for part_id, _ in named)} state no {what} ({stated})")
    # WHY the joint's parts must state the current themselves (Zach, 2026-11-13: a cap is the datasheet's, never a
    # stand-in): a motor that states only its ratio (the rack's CAN 15, robotparts steadywin-gim-unidentified, "no
    # datasheet until the model is known") is not silent, so the check above lets min() fall back to the board's own
    # peak (a c1's 20 A) and the config reads as the joint's while it is the board's. Board first (wired_parts' role
    # order), so every part after it is the joint's: one of them must state max_phase_current.
    if len(parts) > 1 and MoteusConfig.from_part(*parts[1:]).max_current_a is None:
        raise PartConfigError(f"{where}: {', '.join(part_ids[1:])} state no max_phase_current, so the joint's current "
                              f"limit is unknown; the board's own {config.max_current_a:g} A ({part_ids[0]}) is not it")
    return config


def board_configs(serial: str, can_ids: Iterable[int], *, hardware_folders: Iterable[Path] | None = None,
                  wired: Mapping[int, Sequence[str]] | None = None, uuids: Mapping[int, str] | None = None,
                  get_part: Callable[[str], Any] = robotparts_get, strict: bool = False) -> dict[int, BoardConfig]:
    """``{CAN id: BoardConfig}`` for every answering board. ``wired`` ({CAN id: part ids}) replaces the hardware folders
    (default ``folders_from_env()``: ``$DRIVER_MOTEUS_HARDWARE_FOLDERS``, else io-diagnostics' exports); ``uuids`` ({CAN
    id: uuid the scan read}) is checked against a folder's ``uuid_prefix``, so a board moved to another adapter under the same id is not given another joint's parts.
    ``strict`` raises the first ``PartConfigError`` instead of recording it."""

    problems: list[str] = []
    prefixes: dict[int, str] = {}
    if wired is None:
        folders = tuple(hardware_folders) if hardware_folders is not None else folders_from_env()
        wired, prefixes, problems = wired_parts(serial, folders)
    result: dict[int, BoardConfig] = {}
    for can_id in can_ids:
        part_ids = tuple(wired.get(can_id, ()))
        try:
            read = str((uuids or {}).get(can_id) or "").lower().replace("-", "")
            expected = prefixes.get(can_id, "").lower().replace("-", "")
            if expected and read and not read.startswith(expected):
                raise PartConfigError(f"CAN {can_id} on fdcanusb {serial}: uuid {read[:8]} is not the hardware "
                                      f"folder's {expected}; its parts are another board's")
            if not part_ids:
                why = "; ".join(problem for problem in problems if f"CAN {can_id}:" in problem or "did not load" in
                                problem)
                raise PartConfigError(f"CAN {can_id} on fdcanusb {serial}: no board model id (no hardware folder names "
                                      f"this board's parts{'; ' + why if why else ''})")
            result[can_id] = BoardConfig(board_config(serial, can_id, part_ids, get_part), part_ids)
        except PartConfigError as error:
            if strict:
                raise
            result[can_id] = BoardConfig(MoteusConfig(fdcanusb=serial), part_ids, str(error))
    return result


__all__ = ["BoardConfig", "CONFIG_ROLES", "FOLDERS_ENV", "IO_DIAGNOSTICS_HARDWARE", "META_FIELDS", "PartConfigError",
           "board_config", "board_configs", "exported_hardware_folders", "folders_from_env", "robotparts_get",
           "wired_parts"]
