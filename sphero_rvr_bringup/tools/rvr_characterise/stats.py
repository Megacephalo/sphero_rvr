"""Timing statistics for recorded samples."""

from typing import Dict, Sequence


def _percentile(sorted_values: Sequence[float], q: float) -> float:
    k = (len(sorted_values) - 1) * q
    lo, hi = int(k), min(int(k) + 1, len(sorted_values) - 1)
    return sorted_values[lo] + (sorted_values[hi] - sorted_values[lo]) * (k - lo)


def intervals(timestamps: Sequence[float]) -> Dict[str, float]:
    """Return count, p50, p95 and max of the gaps between consecutive timestamps (seconds)."""
    gaps = sorted(b - a for a, b in zip(timestamps, timestamps[1:]))
    if not gaps:
        return {'count': 0, 'p50': 0.0, 'p95': 0.0, 'max': 0.0}
    return {'count': len(gaps), 'p50': _percentile(gaps, 0.5),
            'p95': _percentile(gaps, 0.95), 'max': gaps[-1]}
