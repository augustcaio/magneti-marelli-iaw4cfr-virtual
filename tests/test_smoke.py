from importlib.metadata import version

import iaw4cfr


def test_version_matches_metadata() -> None:
    assert iaw4cfr.__version__ == version("iaw4cfr")
