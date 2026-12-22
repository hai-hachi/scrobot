"""Shared HTTP response serialization for local SCROBOT lab servers."""
from __future__ import annotations

import json
from typing import Any, Mapping


_DISCONNECT_ERRORS = (BrokenPipeError, ConnectionResetError, ConnectionAbortedError)


def send_body(
    handler: Any,
    body: bytes,
    *,
    status: int = 200,
    content_type: str = "application/json; charset=utf-8",
    headers: Mapping[str, str] | None = None,
) -> None:
    """Write a bytes response with common no-cache and browser-safety headers."""
    if not isinstance(body, bytes):
        raise TypeError("HTTP response body must be bytes")
    handler.send_response(status)
    response_headers = {
        "Content-Type": content_type,
        "Content-Length": str(len(body)),
        "Cache-Control": "no-store",
        "X-Content-Type-Options": "nosniff",
    }
    if headers:
        response_headers.update(headers)
    for key, value in response_headers.items():
        handler.send_header(key, value)
    handler.end_headers()
    try:
        handler.wfile.write(body)
    except _DISCONNECT_ERRORS:
        # The client may navigate away while a large lab response is being
        # produced. Close only this HTTP connection; do not affect the service.
        handler.close_connection = True


def send_json(
    handler: Any,
    value: Any,
    *,
    status: int = 200,
    content_type: str = "application/json; charset=utf-8",
    headers: Mapping[str, str] | None = None,
    allow_nan: bool = True,
    ensure_ascii: bool = True,
) -> None:
    """Serialize JSON consistently, with caller-selected compatibility flags."""
    body = json.dumps(
        value, allow_nan=allow_nan, ensure_ascii=ensure_ascii
    ).encode("utf-8")
    send_body(
        handler, body, status=status, content_type=content_type, headers=headers
    )
