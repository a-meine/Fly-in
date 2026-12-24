"""Low-level parsing of comments, bodies, and metadata blocks."""

from __future__ import annotations

from typing import Dict, Tuple

from .errors import ParseError


def strip_comment(line: str) -> str:
    """Return the portion of a line preceding its first comment marker."""
    return line.split("#", 1)[0]


def split_metadata(
    after_colon: str, line_number: int
) -> Tuple[str, Dict[str, str]]:
    """Split a declaration body from one trailing metadata block.

    Metadata is optional, but any opening or closing bracket must be part of a
    single well-formed block. Non-whitespace content after the block is an
    error.
    """
    open_index = after_colon.find("[")
    close_index = after_colon.find("]")

    if open_index == -1:
        if close_index != -1:
            raise ParseError(
                "unexpected closing metadata bracket", line_number
            )
        return after_colon.strip(), {}

    if close_index == -1 or close_index < open_index:
        raise ParseError("unterminated metadata block", line_number)
    if after_colon.find("[", open_index + 1) != -1:
        raise ParseError(
            "multiple metadata blocks are not allowed", line_number
        )
    if after_colon.find("]", close_index + 1) != -1:
        raise ParseError(
            "unexpected closing metadata bracket", line_number
        )
    if after_colon[close_index + 1:].strip():
        raise ParseError(
            "unexpected content after metadata block", line_number
        )

    body = after_colon[:open_index].strip()
    raw_metadata = after_colon[open_index + 1:close_index]
    return body, _parse_tags(raw_metadata, line_number)


def _parse_tags(raw_metadata: str, line_number: int) -> Dict[str, str]:
    """Parse unique, non-empty whitespace-separated ``key=value`` tags."""
    tags: Dict[str, str] = {}
    for token in raw_metadata.split():
        if token.count("=") != 1:
            raise ParseError(
                f"invalid metadata token '{token}'; expected key=value",
                line_number,
            )
        key, value = token.split("=", 1)
        if not key or not value:
            raise ParseError(
                f"invalid metadata token '{token}'; "
                "key and value are required",
                line_number,
            )
        if key in tags:
            raise ParseError(f"duplicate metadata key '{key}'", line_number)
        tags[key] = value
    return tags
