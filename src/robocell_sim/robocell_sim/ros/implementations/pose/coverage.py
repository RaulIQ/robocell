"""Map augmentation from the robot footprint."""

from dataclasses import dataclass
from typing import final

import numpy as np
import numpy.typing as npt


@final
@dataclass(frozen=True)
class Coverage:
    """Preserve measured obstacles when extending the map along the route."""

    _cells: npt.NDArray[np.int8]

    def __call__(
        self, trail: npt.NDArray[np.int64]
    ) -> tuple[npt.NDArray[np.int8], npt.NDArray[np.int64]]:
        """Extend the grid and fill only unknown cells along the trail."""
        height, width = self._cells.shape
        lower = np.minimum(trail.min(axis=0), 0)
        upper = np.maximum(trail.max(axis=0) + 1, (width, height))
        padded = np.pad(
            self._cells,
            ((-lower[1], upper[1] - height), (-lower[0], upper[0] - width)),
            constant_values=-1,
        )
        x, y = (trail - lower).T
        padded[y, x] = np.maximum(padded[y, x], 0)
        return padded, lower
