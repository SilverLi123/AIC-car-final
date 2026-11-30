import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))


@pytest.fixture(scope="session")
def tiny_bag(tmp_path_factory):
    from synthetic_studio import make_demo_bag
    directory = tmp_path_factory.mktemp("studio-bag")
    bag, params = make_demo_bag(directory, "tiny_ring", "baseline", "ring", duration=20.0, fps=8)
    return bag, params


@pytest.fixture(scope="session")
def tiny_cache(tmp_path_factory, tiny_bag):
    from studio.cache import build_cache
    bag, _ = tiny_bag
    cache_root = tmp_path_factory.mktemp("studio-cache")
    result = build_cache(bag, cache_root)
    return result
