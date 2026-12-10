"""Lifted from bam_ws moteus_servo (docs/provenance.md). A few of its tests are not about this package's code.

They stay in bam_ws, where what they check lives:
- the workspace lints scan every hardware tree of bam_ws for unguarded moteus transports and unpaced streams;
- the utils tests drive bam_ws's moteus_servo/utils scripts (can_bus_triage, moteus_swap_ids, moteus_reassign_id,
  moteus_with_targets), which were not lifted;
- the zero-runtime-dependencies check is moteus_servo's packaging rule; driver_moteus depends on the vendor SDK on
  purpose (robotparts PEP 0008 §3: "The vendor SDK is a pinned dependency").
Skipped by name, never edited, so the rest of each file runs exactly as it does in bam_ws.
"""

import pytest

STAYS_IN_BAM_WS = {
    "test_project_metadata_declares_zero_runtime_dependencies": "moteus_servo's packaging rule; driver_moteus pins the vendor SDK (PEP 0008 §3)",
    "test_can_bus_triage_scan_sends_its_real_queries_whole_and_refuses_a_lossy_one": "bam_ws utils/ script, not lifted",
    "test_can_bus_triage_load_pass_never_sends_a_lossy_query_and_reports_why": "bam_ws utils/ script, not lifted",
    "test_moteus_swap_ids_refuses_a_lossy_query_and_changes_nothing": "bam_ws utils/ script, not lifted",
    "test_moteus_swap_ids_gives_its_stream_a_guarded_transport": "bam_ws utils/ script, not lifted",
    "test_moteus_reassign_id_gives_its_stream_a_guarded_transport": "bam_ws utils/ script, not lifted",
    "test_moteus_tool_through_moteus_with_targets_puts_only_frames_that_fit_on_the_wire": "bam_ws utils/ script, not lifted",
    "test_moteus_tools_own_frames_pass_the_guard_whole": "bam_ws utils/ script, not lifted",
    "test_no_moteus_transport_in_the_hardware_trees_is_opened_outside_the_guard": "bam_ws workspace lint",
    "test_every_moteus_stream_in_the_live_trees_is_paced": "bam_ws workspace lint",
}


def pytest_collection_modifyitems(config, items):
    for item in items:
        why = STAYS_IN_BAM_WS.get(item.originalname or item.name)
        if why:
            item.add_marker(pytest.mark.skip(reason=f"stays in bam_ws: {why}"))
