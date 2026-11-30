# SPDX-License-Identifier: MPL-2.0
"""Whether the sign of life is fresh, independent of ROS (unit tested)."""

import math
from typing import Optional


class SignOfLifeWatch:
    """Alive while the last sign of life arrived within ``timeout_s``."""

    def __init__(self, timeout_s: float) -> None:
        if not (math.isfinite(timeout_s) and timeout_s > 0.0):
            raise ValueError(f'timeout_s must be finite and positive, not {timeout_s}')
        self.timeout_s = timeout_s
        self.last_arrival_s: Optional[float] = None

    def arrived(self, now_s: float) -> None:
        """Record a sign of life arriving at ``now_s`` (a monotonic clock)."""
        self.last_arrival_s = now_s

    def alive(self, now_s: float) -> bool:
        """Whether a sign of life arrived within ``timeout_s`` of ``now_s``."""
        return self.last_arrival_s is not None and now_s - self.last_arrival_s <= self.timeout_s

    def age_s(self, now_s: float) -> Optional[float]:
        """Seconds since the last sign of life, or None if none has arrived."""
        return None if self.last_arrival_s is None else now_s - self.last_arrival_s
