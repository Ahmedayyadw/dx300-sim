"""Run synthetic pressure anomaly controls without writing historical artifacts."""

import numpy as np
from sklearn.ensemble import IsolationForest

if __package__:
    from . import synthetic as s
else:
    import synthetic as s


def features(x):
    return np.column_stack(
        (x.mean(1), x.std(1), x.max(1), np.percentile(x, 95, axis=1), (x > 300).mean(1))
    )


def audit_replay():
    """Historical flawed fit for WS08 comparison only. Exclude from model selection."""
    historical, _ = s.cycles(42, 200, mixed=True, varied=False)
    test, labels = s.cycles(123, 400, mixed=True)
    model = IsolationForest(contamination=0.15, random_state=0).fit(features(historical))
    healthy = test[labels == "normal"]
    return int((model.predict(features(healthy)) == -1).sum()), len(healthy)


def evaluate():
    train, calibration, test, labels = s.splits()
    model = IsolationForest(random_state=0).fit(features(train))
    return s.report(lambda x: -model.score_samples(features(x)), calibration, test, labels)


if __name__ == "__main__":
    print("WS08 historical false alarms / healthy", audit_replay())
    evaluate()
