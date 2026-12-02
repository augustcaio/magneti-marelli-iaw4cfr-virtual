import pytest

from iaw4cfr.pinout import PINS, Direction, SignalKind, pin

TABLE_PINS = {
    *(1, 3, 4, 6, 7, 8, 9, 13, 14, 15, 20, 27, 28, 29, 31, 38, 39, 40, 41, 42, 44, 47, 48, 49),
    *(50, 52, 53, 54, 55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 70, 71, 72, 74),
    *(75, 76, 77, 78, 79),
}


def test_every_table_pin_present() -> None:
    assert set(PINS) == TABLE_PINS


def test_keys_match_numbers_in_range() -> None:
    for number, p in PINS.items():
        assert number == p.number
        assert 1 <= number <= 80
        assert p.source_page in (188, 189)


def test_ground_pins_are_ground() -> None:
    for number in (3, 27, 28, 44):
        assert pin(number).direction is Direction.GROUND
        assert pin(number).kind is SignalKind.GROUND
    for p in PINS.values():
        if p.function == "Aterramento" or "malha" in p.function:
            assert p.direction is Direction.GROUND


def test_can_pins() -> None:
    assert pin(6).function.startswith("CAN L")
    assert pin(7).function.startswith("CAN H")
    assert {p.number for p in PINS.values() if p.kind is SignalKind.CAN} == {6, 7}


def test_pins_read_only() -> None:
    with pytest.raises(TypeError):
        PINS[2] = pin(1)  # type: ignore[index]  # MappingProxyType has no __setitem__


@pytest.mark.parametrize("number", [0, 81, -1])
def test_out_of_range_raises_value_error(number: int) -> None:
    with pytest.raises(ValueError):
        pin(number)


@pytest.mark.parametrize("number", [2, 5, 69, 73, 80])
def test_unused_raises_key_error(number: int) -> None:
    with pytest.raises(KeyError):
        pin(number)
