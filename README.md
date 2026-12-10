# driver-moteus

<!-- WHY this README is light (Zach, 2026-12-10): it is the repo's map of content — what it is, how to start, where
everything else lives. Its links go to the published docs pages, so they work on GitHub and on the docs home
alike. The depth lives in docs/ (single source of truth); the docs home includes the marked sections
below verbatim (pymdownx.snippets), so they are written once. Headings are the package standard: keep them. -->

<!-- --8<-- [start:overview] -->
**moteus servo commands + config in → board feedback out, on a real board or its firmware twin, one API**

The moteus driver package (robotparts PEP 0008): the real board through mjbots' moteus SDK and a twin that simulates what runs on the board (position PID, limits, faults, the config key table) behind one API.

📖 **[Docs](https://zacharyyamaoka.github.io/driver-moteus/)** · [Gallery](https://zacharyyamaoka.github.io/driver-moteus/gallery/) · [Contract](https://zacharyyamaoka.github.io/driver-moteus/explanation/contract/) · [Decisions](https://zacharyyamaoka.github.io/driver-moteus/peps/)
<!-- --8<-- [end:overview] -->

## Install

<!-- --8<-- [start:install] -->
```bash
pip install "driver-moteus @ git+https://github.com/zacharyyamaoka/driver-moteus"
```
<!-- --8<-- [end:install] -->

## Quick start

<!-- --8<-- [start:quickstart] -->
```python
import driver_moteus

print(driver_moteus.hello("world"))
```
<!-- --8<-- [end:quickstart] -->

## Scope

<!-- --8<-- [start:scope] -->
**In scope:**

- TODO: the one job, in a line or two.

**Out of scope, and where to look instead:**

- TODO: what callers do themselves, with a link to the package that does it.
<!-- --8<-- [end:scope] -->

## Docs

<!-- --8<-- [start:docs-map] -->
| | |
|---|---|
| [Tutorial](https://zacharyyamaoka.github.io/driver-moteus/tutorial/) | learn it by doing, simple → complex (the gallery, in order) |
| [How-to](https://zacharyyamaoka.github.io/driver-moteus/how-to/) | recipes for one goal each |
| [Reference](https://zacharyyamaoka.github.io/driver-moteus/reference/) | the API, generated from the code |
| [Explanation](https://zacharyyamaoka.github.io/driver-moteus/explanation/) | why: the [contract](https://zacharyyamaoka.github.io/driver-moteus/explanation/contract/), the [decisions](https://zacharyyamaoka.github.io/driver-moteus/peps/) |
<!-- --8<-- [end:docs-map] -->

## Decisions

One record per real decision, in [`docs/peps/`](docs/peps/) (newest first; all of them on the
[docs site](https://zacharyyamaoka.github.io/driver-moteus/peps/)).

<!-- package-graph:decisions — generated from docs/peps frontmatter by tools/package_graph.py -->
- [0001 · driver-moteus follows the package standard (package_template)](docs/peps/0001-adopt-the-package-standard.md) — accepted, 2026-12-10
<!-- /package-graph:decisions -->

## Built on

<!-- --8<-- [start:built-on] -->
<!-- package-graph:built-on — generated from package.toml by tools/package_graph.py; edit package.toml -->
_Nothing yet: add `[[built_on]]` entries to package.toml._
<!-- /package-graph:built-on -->
<!-- --8<-- [end:built-on] -->

## Used by

<!-- --8<-- [start:used-by] -->
<!-- package-graph:used-by — generated from the other packages' built_on by tools/package_graph.py; never hand-edit -->
_No package under the scanned roots lists this one in its `built_on` yet._
<!-- /package-graph:used-by -->
<!-- --8<-- [end:used-by] -->

## License

MIT
