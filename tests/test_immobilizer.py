"""Immobilizer emulation (generic HMAC-SHA256) and its wiring into the Ecu."""

from collections.abc import Callable, Iterator

import pytest

from iaw4cfr import ecu, engine
from iaw4cfr import immobilizer as im
from iaw4cfr.ecu import EngineMode as M
from iaw4cfr.immobilizer import ImmoStatus as S

DT = 0.01
KEY = im.Transponder(b"key-1", b"S" * 32)
ROGUE = im.Transponder(b"key-1", b"X" * 32)  # right id, wrong secret


def counter_source() -> Callable[[int], bytes]:
    """Deterministic challenges: 00.., 01.., 02.. (one per call)."""
    calls: Iterator[int] = iter(range(256))
    return lambda n: bytes([next(calls)]) * n


def make_immo() -> im.Immobilizer:
    return im.Immobilizer({KEY.key_id: KEY.secret}, challenge_source=counter_source())


def key_on(immo: im.Immobilizer) -> bytes:
    """Key off then on; returns the challenge sent on the line."""
    immo.step(DT, ignition_on=False, response=None)
    immo.step(DT, ignition_on=True, response=None)
    assert immo.challenge is not None
    return immo.challenge


def attempt(immo: im.Immobilizer, response: tuple[bytes, bytes] | None) -> S:
    key_on(immo)
    return immo.step(DT, ignition_on=True, response=response)


# --- Immobilizer alone -----------------------------------------------------------------


def test_valid_key_authorized_until_key_off() -> None:
    immo = make_immo()
    c = key_on(immo)
    assert immo.status is S.WAITING
    assert immo.step(DT, ignition_on=True, response=(KEY.key_id, KEY.respond(c))) is S.AUTHORIZED
    assert immo.challenge is None
    assert immo.step(DT, ignition_on=True, response=None) is S.AUTHORIZED
    assert immo.step(DT, ignition_on=False, response=None) is S.WAITING


@pytest.mark.parametrize(
    "make_response",
    [
        lambda c: (b"unknown", KEY.respond(c)),
        lambda c: (KEY.key_id, ROGUE.respond(c)),
        lambda c: (KEY.key_id, KEY.respond(c)[:-1]),  # wrong length
        lambda c: (KEY.key_id, KEY.respond(c) + b"\0"),  # wrong length
    ],
    ids=["unknown_id", "wrong_mac", "short_mac", "long_mac"],
)
def test_bad_response_denied(make_response: Callable[[bytes], tuple[bytes, bytes]]) -> None:
    immo = make_immo()
    c = key_on(immo)
    assert immo.step(DT, ignition_on=True, response=make_response(c)) is S.DENIED
    # One try per cycle: even the right answer is ignored now.
    assert immo.step(DT, ignition_on=True, response=(KEY.key_id, KEY.respond(c))) is S.DENIED


def test_timeout_denied_and_late_answer_ignored() -> None:
    immo = make_immo()
    c = key_on(immo)
    for _ in range(round(im.RESPONSE_TIMEOUT_S / DT) - 1):  # float sum, stay clear of edge
        assert immo.step(DT, ignition_on=True, response=None) is S.WAITING
    late = (KEY.key_id, KEY.respond(c))
    assert immo.step(DT * 2, ignition_on=True, response=late) is S.DENIED


def test_replay_from_previous_cycle_denied() -> None:
    immo = make_immo()
    c1 = key_on(immo)
    captured = (KEY.key_id, KEY.respond(c1))
    assert immo.step(DT, ignition_on=True, response=captured) is S.AUTHORIZED
    c2 = key_on(immo)
    assert c2 != c1
    assert immo.step(DT, ignition_on=True, response=captured) is S.DENIED


def test_new_deterministic_challenge_every_key_on() -> None:
    immo = make_immo()
    seen = [key_on(immo) for _ in range(3)]
    assert seen == [bytes([i]) * im.CHALLENGE_BYTES for i in range(3)]
    assert len(seen[0]) >= 8


def test_default_source_is_random() -> None:
    immo = im.Immobilizer({KEY.key_id: KEY.secret})
    assert key_on(immo) != key_on(immo)


def test_lockout_survives_key_cycling_then_expires() -> None:
    immo = make_immo()
    for _ in range(im.MAX_FAILURES):
        assert attempt(immo, (b"guess", b"\0" * 32)) is S.DENIED
    assert immo.locked_out
    # Key cycling neither resets the lockout nor issues a challenge to guess against.
    for _ in range(5):
        immo.step(DT, ignition_on=False, response=None)
        assert immo.step(DT, ignition_on=True, response=None) is S.DENIED
        assert immo.challenge is None
    immo.step(DT, ignition_on=True, response=None)
    immo.step(im.LOCKOUT_S, ignition_on=False, response=None)
    assert not immo.locked_out
    c = key_on(immo)
    assert immo.step(DT, ignition_on=True, response=(KEY.key_id, KEY.respond(c))) is S.AUTHORIZED


def test_failures_below_limit_reset_on_success() -> None:
    immo = make_immo()
    for _ in range(im.MAX_FAILURES - 1):
        attempt(immo, (b"guess", b"\0" * 32))
    c = key_on(immo)
    immo.step(DT, ignition_on=True, response=(KEY.key_id, KEY.respond(c)))
    for _ in range(im.MAX_FAILURES - 1):
        attempt(immo, (b"guess", b"\0" * 32))
    assert not immo.locked_out


def test_repr_has_no_secret() -> None:
    immo = make_immo()
    for text in (repr(KEY), str(KEY), repr(immo), str(immo)):
        assert "SSSS" not in text
        assert KEY.secret.hex() not in text


def test_paired_key_limit() -> None:
    keys = {bytes([i]): b"S" * 32 for i in range(im.MAX_PAIRED_KEYS)}
    im.Immobilizer(keys)
    with pytest.raises(ValueError, match="max"):
        im.Immobilizer({**keys, b"extra": b"S" * 32})


@pytest.mark.parametrize("key_id,secret", [(b"", b"S" * 32), (b"k", b"short")])
def test_bad_pairing_rejected(key_id: bytes, secret: bytes) -> None:
    with pytest.raises(ValueError):
        im.Immobilizer({key_id: secret})


def test_bad_challenge_source_raises() -> None:
    immo = im.Immobilizer({KEY.key_id: KEY.secret}, challenge_source=lambda n: b"\0")
    with pytest.raises(ValueError):
        immo.step(DT, ignition_on=True, response=None)


# --- Wired into the Ecu with the engine model ------------------------------------------


class Rig:
    def __init__(self, immo: im.Immobilizer | None) -> None:
        self.engine = engine.Engine(ambient_c=25.0, baro_kpa=100.0)
        self.ecu = ecu.Ecu(immobilizer=immo)
        self.last: ecu.EcuOutputs | None = None

    def run(
        self,
        seconds: float,
        *,
        ignition_on: bool = True,
        starter_on: bool = False,
        key: im.Transponder | None = None,
        response: tuple[bytes, bytes] | None = None,
    ) -> ecu.EcuOutputs:
        """``key`` answers whatever challenge the ECU sent on the previous step."""
        for _ in range(round(seconds / DT)):
            s = self.engine.state
            v = engine.sensor_voltages(s)
            challenge = self.last.immo_challenge if self.last else None
            if key is not None and challenge is not None:
                response = (key.key_id, key.respond(challenge))
            self.last = self.ecu.step(
                DT,
                ecu.EcuInputs(
                    ignition_on=ignition_on,
                    air_temp_v=v["air_temp_v"],
                    coolant_v=v["coolant_v"],
                    map_v=v["map_v"],
                    ckp_frequency_hz=engine.ckp_frequency_hz(s.rpm),
                    throttle_pct=0.0,
                    lambda_v=engine.lambda_voltage(s.lambda_actual, sensor_ready=True),
                    vss_frequency_hz=engine.vss_frequency_hz(s.vehicle_speed_kmh),
                    immo_response=response,
                ),
            )
            self.engine.step(
                DT, throttle_pct=0.0, starter_on=starter_on, combustion=self.last.combustion
            )
        assert self.last is not None
        return self.last


def test_ecu_paired_key_cranks_then_idles() -> None:
    rig = Rig(make_immo())
    out = rig.run(0.01)
    assert out.immo_challenge is not None and not out.immo_authorized
    assert out.actuators.starter_inhibit
    out = rig.run(0.1, key=KEY)
    assert out.immo_authorized and out.immo_challenge is None
    assert not out.actuators.starter_inhibit
    assert rig.run(0.1, starter_on=True).mode is M.CRANK
    rig.run(1.0, starter_on=True)
    out = rig.run(3.0)
    assert out.mode is M.IDLE and out.combustion


@pytest.mark.parametrize(
    "key,response",
    [
        (ROGUE, None),
        (im.Transponder(b"unknown", KEY.secret), None),
        (None, (KEY.key_id, b"\0" * 31)),  # wrong length
        (None, None),  # no answer before the timeout
    ],
    ids=["wrong_mac", "unknown_id", "wrong_length", "timeout"],
)
def test_ecu_denied_blocks_start(
    key: im.Transponder | None, response: tuple[bytes, bytes] | None
) -> None:
    rig = Rig(make_immo())
    rig.run(im.RESPONSE_TIMEOUT_S + 0.1, key=key, response=response)
    out = rig.run(1.0, starter_on=True, key=key, response=response)
    assert out.mode is M.CRANK  # engine model turns; the ECU still vetoes fuel and spark
    assert not out.immo_authorized
    assert not out.combustion
    assert out.actuators.starter_inhibit
    assert out.injection_ms == 0.0


def test_ecu_fails_closed_on_internal_error() -> None:
    def broken(n: int) -> bytes:
        raise OSError("entropy source down")

    rig = Rig(im.Immobilizer({KEY.key_id: KEY.secret}, challenge_source=broken))
    out = rig.run(0.5, starter_on=True, key=KEY)
    assert not out.immo_authorized and not out.combustion
    assert out.actuators.starter_inhibit


def test_ecu_malformed_response_fails_closed() -> None:
    rig = Rig(make_immo())
    rig.run(0.01)
    bad: tuple[bytes, bytes] = (KEY.key_id, "not-bytes")  # type: ignore[assignment]  # garbage on purpose
    out = rig.run(0.1, response=bad)
    assert not out.immo_authorized and out.actuators.starter_inhibit


def test_ecu_not_fitted_always_authorized() -> None:
    out = Rig(None).run(0.01)
    assert out.immo_authorized and out.immo_challenge is None
    assert not out.actuators.starter_inhibit
