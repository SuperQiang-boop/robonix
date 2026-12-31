#!/usr/bin/env python3
"""Robonix primitive for allowlisted Unitree G1 upper-arm preset actions."""

from __future__ import annotations

import logging
import os
import socket
import subprocess
import threading
from pathlib import Path

from robonix_api import Err, Ok, Primitive

import g1_arm_pb2


ACK = "G1_ARM_ACTIONS_APPROVED"
ALLOWED_ACTIONS = {
    # Standard actions from SDK2
    "release_arm",
    "turn_back_wave",
    "blow_kiss_with_both_hands",
    "blow_kiss_with_left_hand",
    "blow_kiss_with_right_hand",
    "both_hands_up",
    "clamp",
    "high_five",
    "hug",
    "make_heart_with_both_hands",
    "make_heart_with_right_hand",
    "refuse",
    "right_hand_up",
    "ultraman_ray",
    "wave_under_head",
    "wave_above_head",
    "shake_hand",
    "box_left_hand_win",
    "box_right_hand_win",
    "box_both_hand_win",
    "right_hand_on_heart",
    "both_hands_up_deviate_right",
    "forward_push",
    # Custom actions
    "Waist_Drum_Dance",
    "Spin_discs",
    "Scratch_head",
    "Throw_money",
}

logging.basicConfig(
    level=os.environ.get("G1_ARM_LOG_LEVEL", "INFO").upper(),
    format="[g1_arm] %(levelname)s %(message)s",
)
log = logging.getLogger("g1_arm")

arm = Primitive(id="g1_arm", namespace="robonix/primitive/arm")

_package_root = Path(
    os.environ.get("RBNX_PACKAGE_ROOT", str(Path(__file__).resolve().parents[1]))
).resolve()
_helper = _package_root / "rbnx-build" / "sdk" / "install" / "bin" / "g1_arm_action_cli"
_network_interface = ""
_nx_socket = None
_allow_actions = False
_acknowledgement = ""
_timeout_s = 15.0
_action_lock = threading.Lock()


def _as_bool(value: object, default: bool = False) -> bool:
    """Parse Robonix manifest/env booleans and reject ambiguous text."""
    if isinstance(value, bool):
        return value
    if value is None:
        return default
    text = str(value).strip().casefold()
    if text in {"1", "true", "yes", "on"}:
        return True
    if text in {"0", "false", "no", "off", ""}:
        return False
    raise ValueError(f"invalid boolean value {value!r}")


def _response(action: str, accepted: bool, detail: str):
    """Build the generated action response with a normalized action echo."""
    return g1_arm_pb2.RunArmAction_Response(
        accepted=accepted,
        detail=detail,
        action=action,
    )


@arm.on_init
def init(config: dict):
    """Validate static config and keep SDK2 unopened until an action call."""
    global _nx_socket, _network_interface, _allow_actions, _acknowledgement, _timeout_s
    try:
        _network_interface = str(
            config.get(
                "network_interface",
                os.environ.get("G1_NETWORK_INTERFACE", ""),
            )
        ).strip()
        _allow_actions = _as_bool(
            config.get("allow_actions", os.environ.get("G1_ARM_ACTIONS_ENABLED")),
            False,
        )
        _acknowledgement = str(
            config.get(
                "action_ack",
                os.environ.get("G1_ARM_ACTION_ACK", ""),
            )
        ).strip()
        _timeout_s = float(config.get("action_timeout_s", 15.0))
    except (TypeError, ValueError) as exc:
        return Err(f"invalid g1 arm config: {exc}")

    _nx_socket = None
    if config.get("nx_link") is True:
        if os.getenv("G1_NX_MODE") != ("manual" if _allow_actions else "check") or (
            _allow_actions and os.getenv("G1_NX_CONFIRM") != "MANUAL"
        ):
            return Err("NX mode or operator confirmation missing")
        _nx_socket = os.environ["G1_IPC_SOCKET"] + ".arm"
    elif os.getenv("G1_NX_MODE"):
        return Err("NX deployment requires nx_link")
    elif not _helper.is_file() or not os.access(_helper, os.X_OK):
        return Err(f"g1 arm action helper not built: {_helper}")
    if _allow_actions and not _network_interface:
        return Err("network_interface is required when allow_actions=true")
    log.info(
        "initialized with actions=%s interface=%s",
        "enabled" if _allow_actions else "disabled",
        _network_interface or "<unset>",
    )
    return Ok()


@arm.grpc("robonix/primitive/arm/action")
def run_arm_action(req: "g1_arm_pb2.RunArmAction_Request"):
    """Serialize presets and release so timed-out callers cannot reorder actions."""
    with _action_lock:
        return _execute_arm_action(req)


def _execute_arm_action(req: "g1_arm_pb2.RunArmAction_Request"):
    """Execute one allowlisted SDK2 preset action through the helper."""
    action = str(req.action or "").strip()
    if action not in ALLOWED_ACTIONS:
        allowed = ", ".join(sorted(ALLOWED_ACTIONS))
        return _response(action, False, f"unsupported action; allowed: {allowed}")
    if not _allow_actions or os.getenv("G1_ONBOARD_CHECK") == "1":
        return _response(action, False, "G1 arm actions are disabled")
    if _acknowledgement != ACK:
        return _response(action, False, f"exact acknowledgement required: {ACK}")

    if _nx_socket:
        try:
            with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as peer:
                peer.settimeout(_timeout_s)
                peer.connect(_nx_socket)
                peer.sendall(action.encode("ascii"))
                if peer.recv(32) == b"0":
                    return _response(action, True, "accepted")
        except OSError as exc:
            log.error("NX arm link: %s", exc)
        return _response(action, False, "NX action unconfirmed, do not retry automatically")

    env = os.environ.copy()
    lib_dir = _package_root / "rbnx-build" / "sdk" / "install" / "lib"
    env["LD_LIBRARY_PATH"] = f"{lib_dir}:{env.get('LD_LIBRARY_PATH', '')}"
    argv = [
        str(_helper),
        "--interface",
        _network_interface,
        "--action",
        action,
        "--motion-ack",
        _acknowledgement,
    ]
    try:
        result = subprocess.run(
            argv,
            env=env,
            cwd=str(_package_root),
            text=True,
            capture_output=True,
            timeout=_timeout_s,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return _response(action, False, f"action timed out after {_timeout_s:.1f}s")
    except OSError as exc:
        return _response(action, False, f"failed to start helper: {exc}")

    output = (result.stdout + result.stderr).strip()
    if result.returncode != 0:
        detail = output or f"helper exited with code {result.returncode}"
        return _response(action, False, detail)
    return _response(action, True, output or "accepted")


@arm.on_shutdown
def shutdown():
    """No persistent SDK2 resources are held by the Python provider."""
    return Ok()


if __name__ == "__main__":
    arm.run()
