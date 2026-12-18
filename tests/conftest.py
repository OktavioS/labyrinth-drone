import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from labyrinth_drone.domain.grid import FREE, OCCUPIED, square_frame  # noqa: E402


@pytest.fixture
def frame():
    return square_frame(10.0, 0.05)


@pytest.fixture
def room(frame):
    """Кімната 10 x 10 м; стіна x = 0 має прохід угорі, де y > 2,5 м."""
    cells = np.full(frame.shape, FREE, dtype=np.int8)
    cells[[0, -1], :] = cells[:, [0, -1]] = OCCUPIED
    cells[:150, 98:102] = OCCUPIED
    return cells
