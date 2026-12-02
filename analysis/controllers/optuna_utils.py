"""Ortak Optuna hiperparametre arama yardimcilari."""

from __future__ import annotations


def recommended_total_trials(n_dim: int) -> int:
    """Scale total trial budget proportionally with parameter dimension (30 * d)."""
    return max(30, 30 * int(n_dim))


def recommended_startup_trials(n_dim: int, n_trials: int) -> int:
    """Choose TPE random startup trials scaled to dimensionality and budget."""
    return max(10, min(6 * int(n_dim), max(10, int(n_trials) // 3)))
