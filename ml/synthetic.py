"""Synthetic waveform controls only. All amplitudes and stressors are ESTIMATED [CHECK].

Each independent draw is a complete 20 s cycle. Droop and pulse are signal
perturbations, without any physical leakage or relief-valve interpretation.
"""

import numpy as np
from scipy.signal import resample_poly

FS = 100
T = np.arange(0, 20, 1 / FS)


def template(t, lift=1, dig=1):
    return (
        40
        + 180 * dig * np.exp(-(((t - 5) / 2) ** 2))
        + 120 * lift * np.exp(-(((t - 11) / 1.5) ** 2))
    )


BASE = template(T)


def cycles(seed, n, mixed=False, varied=True):
    """Match WS08 draw order for the mixed replay and varied test set."""
    rng = np.random.default_rng(seed)
    data, labels = [], []
    for _ in range(n):
        label = "normal"
        if mixed:
            probs = [0.80, 0.10, 0.10] if varied else [0.90, 0.05, 0.05]
            label = rng.choice(["normal", "droop", "pulse"], p=probs)
        p = BASE * (rng.uniform(0.65, 1.10) if varied else 1.0)
        if label == "droop":
            p *= rng.uniform(0.6, 0.8)
        elif label == "pulse":
            k = rng.integers(3 * FS, 15 * FS)
            p[k : k + FS // 2] = 350
        data.append(p + rng.normal(0, 4, T.size))
        labels.append(label)
    return np.array(data), np.array(labels)


def splits():
    train, _ = cycles(999, 400)
    calibration, _ = cycles(1001, 1000)
    test, labels = cycles(123, 400, mixed=True)
    return train, calibration, test, labels


def downsample(x):
    return resample_poly(x, 1, 10, axis=-1, padtype="line").astype(np.float32)


def stress_sets():
    """Paired healthy stress tests. Proxy changes only, no calibrated soil or thermal model."""
    rng = np.random.default_rng(2026)
    noise = rng.normal(0, 4, (200, len(T)))
    scale = rng.uniform(0.70, 1.05, (200, 1))
    yield "load", BASE * scale + noise
    yield "payload_proxy_lift_amplitude", template(T, lift=scale) + noise
    yield "soil_proxy_dig_amplitude", template(T, dig=scale) + noise
    yield "speed_time_warp", template(T * rng.uniform(0.9, 1.1, (200, 1))) + noise
    yield "sensor_noise_x2", BASE + 2 * noise
    yield "temperature_proxy_sensor_offset_bar", BASE + noise + rng.uniform(-5, 5, (200, 1))


def report(score, calibration, test, labels):
    """Freeze an illustrative 99th percentile before scoring held-out cycles."""
    threshold = np.percentile(score(calibration), 99)
    alarms = score(test) > threshold
    normal = labels == "normal"
    metrics = dict(
        healthy=int(normal.sum()),
        false_alarms=int(alarms[normal].sum()),
        fpr=float(alarms[normal].mean()),
    )
    for label in ("droop", "pulse"):
        metrics[label + "_recall"] = float(alarms[labels == label].mean())
    print("Synthetic only, 20 s batch scoring", metrics)
    for condition, data in stress_sets():
        print(condition, "healthy alarms", int((score(data) > threshold).sum()), "/", len(data))
    return metrics
