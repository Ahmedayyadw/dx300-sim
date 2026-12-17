"""Synthetic diagnostic controls, independent of DX300 validation."""

import importlib

import numpy as np
import pytest

from ml import synthetic as s


def test_independent_healthy_fit_and_calibration():
    train, calibration, test, labels = s.splits()
    assert set(labels) == {"normal", "droop", "pulse"}
    for healthy in (train, calibration):
        assert healthy.max() < 300
        assert np.ptp(healthy.mean(axis=1)) > 20
    rows = np.vstack([train, calibration, test])
    assert len(set(map(bytes, rows))) == len(rows)
    np.testing.assert_array_equal(test, s.splits()[2])


def test_filter_suppresses_alias_and_retains_short_pulse_at_all_phases():
    x = np.zeros((10, 2000))
    for i in range(10):
        x[i, 1000 + i : 1008 + i] = 1
    assert np.all(s.downsample(x).max(axis=1) > 0.3)
    high = np.cos(2 * np.pi * 20 * np.arange(2000) / 100)
    assert np.abs(s.downsample(high)[15:-15]).max() < 0.01


def test_false_alarm_replay_and_holdout():
    pytest.importorskip("sklearn")
    forest = importlib.import_module("ml.01_fault_iforest")
    assert forest.audit_replay() == (316, 324)
    report = forest.evaluate()
    assert report["healthy"] == 324
    assert report["false_alarms"] < 32
    assert 0 < report["droop_recall"] < 1
    assert report["pulse_recall"] > 0.8


def test_lstm_is_import_safe_and_preserves_shape():
    torch = pytest.importorskip("torch")
    model = importlib.import_module("ml.02_lstm_autoencoder").LSTMAE()
    with torch.no_grad():
        assert model(torch.zeros(2, 10, 1)).shape == (2, 10, 1)
