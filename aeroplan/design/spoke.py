"""Design spoke: a saved design (parameter changes) -> the geometry and mass model of the ADH document. See README.md."""
from __future__ import annotations

from typing import Any, Dict, List, Optional

from aeroplan.spokes import Context

from .params import apply_changes
from .settings import from_dict

NAME = "Design"


def ingest(doc: Dict[str, Any], ctx: Context) -> Optional[List[str]]:
    """Apply the `changes` of settings/<aircraft>.yaml to the document. None when there is nothing to apply. A change
    whose value the document already has gives no line, so a second build changes nothing."""
    data = ctx.settings()
    if not data.get("changes"):
        return None
    cfg = from_dict(data, ctx.settings_file.name)
    lines = apply_changes(doc, cfg, cfg.changes)
    if not lines:
        return ["design: the document has every saved value"]
    ref = ctx.source_ref(ctx.settings_file, "design changes (parameter values)")
    return lines + [f"design: from {ref['asset'][:20]}. Run the flow5 and AeroSandbox jobs again: the aero model is older"]
