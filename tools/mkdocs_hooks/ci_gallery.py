"""Leave out, on a CI runner, the gallery examples that read robotparts' private datasheets.

WHY a hook, not an env var in docs.yml: docs.yml is the template's file byte for byte (package-standard PS102), so the
job cannot set GALLERY_IGNORE. plot_04 and plot_05 read the GIM4305-10 / moteus-c1 datasheets from robotparts, which is
private and a local checkout, so a GitHub runner cannot run them (they drew a placeholder card before). GitHub sets
GITHUB_ACTIONS=true; on a developer machine nothing changes and every example runs.
"""

import os

from mkdocs.plugins import event_priority

CI_IGNORE = r"(__init__|00_vendor_only|plot_04_c1_gim4305|plot_05_pendulum_end_to_end)\.py"


@event_priority(100)  # before the gallery plugin reads its own config
def on_config(config):
    if os.environ.get("GITHUB_ACTIONS") == "true" and "GALLERY_IGNORE" not in os.environ:
        config.plugins["gallery"].config["ignore_pattern"] = CI_IGNORE
    return config
