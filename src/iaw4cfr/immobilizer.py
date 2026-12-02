"""Immobilizer: the ECU authenticates the key transponder before it allows a start.

GENERIC EMULATION, NOT THE REAL PROTOCOL. The real Ford/Magneti Marelli transponder
protocol and cryptography are proprietary and are not in our source; nothing here
reproduces or reverses them. This module stands in with a plain HMAC-SHA256
challenge-response (stdlib ``hmac``/``hashlib``) carried logically on the transceiver
line, ECU pins 4/13 ("Módulo transceptor com a antena para chave eletrônica" pins 03/04,
p. 188). Every value below is ``shortcut:``.

Per key-on cycle the ECU sends one fresh challenge and accepts one response
``(key_id, mac)`` within ``RESPONSE_TIMEOUT_S``. ``MAX_FAILURES`` consecutive denials start
a ``LOCKOUT_S`` lockout that key cycling does not reset. Key off clears authorization and
drops the challenge, so a response from an earlier cycle cannot be replayed.
Secrets never appear in ``repr``. Key learning, warning lamp, DTCs and persistence are
not modeled.
"""

import hashlib
import hmac
import secrets
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field
from enum import Enum
from typing import Final

CHALLENGE_BYTES: Final = 16  # shortcut: generic nonce size, real transponder size unknown
MIN_SECRET_BYTES: Final = 16  # shortcut: generic HMAC key floor, not from source
MAX_PAIRED_KEYS: Final = 8  # shortcut: typical key count limit, not in source
RESPONSE_TIMEOUT_S: Final = 0.5  # shortcut: assumed transponder reply window
MAX_FAILURES: Final = 3  # shortcut: assumed consecutive denials before lockout
LOCKOUT_S: Final = 60.0  # shortcut: assumed lockout length, simulated seconds


def compute_mac(secret: bytes, challenge: bytes) -> bytes:
    return hmac.new(secret, challenge, hashlib.sha256).digest()


@dataclass(frozen=True, slots=True)
class Transponder:
    key_id: bytes
    secret: bytes = field(repr=False, compare=False)  # kept out of __eq__/__hash__

    def respond(self, challenge: bytes) -> bytes:
        return compute_mac(self.secret, challenge)


class ImmoStatus(Enum):
    WAITING = "waiting"  # key off, or challenge sent and no answer yet
    AUTHORIZED = "authorized"
    DENIED = "denied"  # until the next key-on


class Immobilizer:
    """Holds paired keys, the live challenge and the brute-force counter between steps."""

    __slots__ = (
        "_challenge",
        "_elapsed_s",
        "_failures",
        "_lockout_left_s",
        "_paired",
        "_source",
        "_status",
    )

    def __init__(
        self,
        paired: Mapping[bytes, bytes | bytearray],
        challenge_source: Callable[[int], bytes] = secrets.token_bytes,
    ) -> None:
        if len(paired) > MAX_PAIRED_KEYS:
            raise ValueError(f"{len(paired)} paired keys, max is {MAX_PAIRED_KEYS}")
        for key_id, secret in paired.items():
            if not isinstance(key_id, bytes | bytearray) or not isinstance(
                secret, bytes | bytearray
            ):
                raise ValueError("paired key_id and secret must be bytes")  # no values: secret
            if not key_id or len(secret) < MIN_SECRET_BYTES:
                # Message names the key only; the secret must never reach a log.
                raise ValueError(f"key {key_id.hex()}: empty id or secret < {MIN_SECRET_BYTES} B")
        # Copies: callers cannot add keys or mutate a bytearray secret after pairing.
        self._paired = {bytes(k): bytes(s) for k, s in paired.items()}
        self._source = challenge_source
        self._status = ImmoStatus.WAITING
        self._challenge: bytes | None = None
        self._elapsed_s = 0.0
        self._failures = 0
        self._lockout_left_s = 0.0

    @property
    def status(self) -> ImmoStatus:
        return self._status

    @property
    def challenge(self) -> bytes | None:
        """Challenge on the transceiver line now; None when nothing is being asked."""
        return self._challenge

    @property
    def locked_out(self) -> bool:
        return self._lockout_left_s > 0.0

    def step(
        self, dt_s: float, *, ignition_on: bool, response: tuple[bytes, bytes] | None
    ) -> ImmoStatus:
        if not dt_s > 0.0:
            raise ValueError(f"dt_s={dt_s} must be > 0")
        # shortcut: lockout runs on while key off (ECU always stepped); a real ECU may
        # count only powered time. Failures and lockout survive key-off on purpose.
        self._lockout_left_s = max(0.0, self._lockout_left_s - dt_s)
        if not ignition_on:
            self._status = ImmoStatus.WAITING
            self._challenge = None
            return self._status
        if self._status is not ImmoStatus.WAITING:
            return self._status  # one challenge per key-on cycle
        if self._challenge is None:
            if self.locked_out:
                self._status = ImmoStatus.DENIED  # no challenge, so no guess, while locked
                return self._status
            challenge = self._source(CHALLENGE_BYTES)
            if not isinstance(challenge, bytes) or len(challenge) != CHALLENGE_BYTES:
                raise ValueError(f"challenge source must give {CHALLENGE_BYTES} bytes")
            self._challenge = challenge
            self._elapsed_s = 0.0
            return self._status  # a reply can only come after the challenge is sent
        self._elapsed_s += dt_s
        if self._elapsed_s > RESPONSE_TIMEOUT_S:
            self._finish(ok=False)
        elif response is not None:
            self._finish(ok=self._verify(self._challenge, response))
        return self._status

    def _verify(self, challenge: bytes, response: object) -> bool:
        # Malformed input is a plain failure, checked before the lookup so paired and
        # unpaired ids look the same.
        if not isinstance(response, tuple) or len(response) != 2:
            return False
        key_id, mac = response
        if not isinstance(key_id, bytes) or not isinstance(mac, bytes | bytearray):
            return False
        secret = self._paired.get(key_id)
        if secret is None:
            return False
        # compare_digest is constant time and returns False on a length mismatch.
        return hmac.compare_digest(mac, compute_mac(secret, challenge))

    def _finish(self, *, ok: bool) -> None:
        self._status = ImmoStatus.AUTHORIZED if ok else ImmoStatus.DENIED
        self._challenge = None  # stop asking; key off is needed for a new one
        self._failures = 0 if ok else self._failures + 1
        if self._failures >= MAX_FAILURES:
            self._failures = 0
            self._lockout_left_s = LOCKOUT_S
