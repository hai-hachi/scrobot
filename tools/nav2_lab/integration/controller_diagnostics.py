"""Recover the underlying Nav2 controller exception behind FollowPath UNKNOWN=100.

ROS 2 Jazzy's controller server catches arbitrary std::exceptions,
logs e.what(), and returns UNKNOWN=100 without an error_msg. Restrict the
search to controller_server ERROR/FATAL lines logged AFTER the trial began
so setup warnings / previous runs cannot be mistaken for the cause.
"""
import re
from pathlib import Path


CONTROLLER_ERROR = re.compile(
    r"(?:\[controller_server(?:-\d+)?\]|\[controller_server\s*\])",
    re.IGNORECASE)
FAILURE_LINE = re.compile(r"\[(?:ERROR|FATAL)\]", re.IGNORECASE)


def controller_error_lines(path, from_byte=0, max_bytes=1048576):
    if not path:
        return []
    try:
        source=Path(path)
        size=source.stat().st_size
        start=max(int(from_byte), max(0,size-max_bytes))
        with source.open("rb") as handle:
            if start:
                handle.seek(start-1)
                preceding=handle.read(1)
            else:
                preceding=b"\n"
            handle.seek(start)
            raw=handle.read(max_bytes)
    except (OSError,TypeError,ValueError):
        return []
    if start>0 and preceding!=b"\n" and raw:
        # The seek may land mid-line. Preserve first full line when
        # the trial began exactly after a newline.
        split=raw.find(b"\n")
        raw=raw[split+1:] if split!=-1 else b""
    lines=[]
    for item in raw.decode("utf-8","replace").splitlines():
        if CONTROLLER_ERROR.search(item) and FAILURE_LINE.search(item):
            lines.append(item.strip()[-1200:])
    return lines[-12:]


def explain_controller_errors(lines):
    """Classify only explicit log signatures, not speculative causes."""
    if not lines:
        return {}
    # The last controller_server error is closest to the action abort.
    # Earlier errors from a retried control cycle cannot override it.
    text=lines[-1].lower()
    if "smc ii.3 singular denominator" in text:
        return {"reason":"smc_singularity",
                "source":"SMC controller",
                "label":"SMC II.3 singular denominator e_x"}
    if "full smc singular denominator" in text:
        return {"reason":"smc_singularity",
                "source":"SMC controller",
                "label":"SMC singular denominator 1 + lambda_y * e_x"}
    if "failed to find goal checker name" in text:
        return {"reason":"goal_checker_not_found",
                "source":"Nav2 controller server",
                "label":"Goal checker ID not found"}
    if "failed to find progress checker name" in text:
        return {"reason":"progress_checker_not_found",
                "source":"Nav2 controller server",
                "label":"Progress checker ID not found"}
    return {"reason":"follow_path_unknown",
            "source":"Nav2 controller server",
            "label":"Unknown FollowPath error; see controller log"}


def nav2_follow_path_name(code):
    return {
        0:"NONE",100:"UNKNOWN",101:"INVALID_CONTROLLER",
        102:"TF_ERROR",103:"INVALID_PATH",104:"PATIENCE_EXCEEDED",
        105:"FAILED_TO_MAKE_PROGRESS",106:"NO_VALID_CONTROL",
        107:"CONTROLLER_TIMED_OUT",
    }.get(code,"UNRECOGNIZED")


def describe_follow_path(code,message,stack_log=None,from_byte=0):
    name=nav2_follow_path_name(code)
    lines=controller_error_lines(stack_log,from_byte)
    data={"follow_path_error_name":name,
          "controller_log_evidence":lines}
    if code==100:
        cause=explain_controller_errors(lines)
        if cause:
            data.update({"failure_reason":cause["reason"],
                         "failure_source":cause["source"],
                         "failure_label":cause["label"]})
        else:
            data.update({"failure_reason":"follow_path_unknown",
                         "failure_source":"Nav2 controller server",
                         "failure_label":"UNKNOWN (100) — no underlying log yet"})
    if lines:
        data["controller_log_excerpt"]="\n".join(lines)
    return data
