"""Offline navigation for installed Markdown guides and extension packages."""

from __future__ import annotations

import re
from collections.abc import Iterable, Mapping


def guide_links(
    text: str, *, topics: Iterable[str], examples: Mapping[str, str]
) -> dict[str, dict[str, str]]:
    """Index relative inline links used by the guides, without opening any files.

    Keys preserve the Markdown paths (without fragments). Values identify a
    public guide or example name in this distribution, or a source-only link.
    """
    available = {topic + ".md": {"guide": topic} for topic in topics}
    for path, name in examples.items():
        available["../examples/" + path] = {"example": name}
    paths = set()
    for target in re.findall(r"\]\(([^)\s]+)\)", text):
        path = target.partition("#")[0]
        if path and ":" not in path and not path.startswith("/"):
            paths.add(path)
    return {path: available.get(path, {"source": path}) for path in sorted(paths)}
