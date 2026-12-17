"""Steady shared supply bounds, no assumed storage or regenerative credit."""
import numpy as np

KGF_CM2_PA = 98066.5
SWING_CRACK_PA = 275 * KGF_CM2_PA
POWER_REFERENCE_W = (494/60000)*(330*KGF_CM2_PA)


def dispatch(flow, pressure, shaft_kw, max_lpm, efficiency):
    """Proportional delivery under pooled flow and independent branch pressure.

    flow [L/min] and pressure [bar] are positive inlet demands on the last axis.
    This optimistic independent-pressure bound neglects spool losses.
    """
    q,p=np.broadcast_arrays(flow,pressure)
    if not (0<efficiency<=1 and shaft_kw>0 and max_lpm>0) or not np.isfinite([q,p]).all() or np.any(q<0) or np.any(p<0):
        raise ValueError("Need finite nonnegative forward supply demands")
    kw=(p*q).sum(axis=-1)/600/efficiency
    ratio=np.maximum(1,np.maximum(q.sum(axis=-1)/max_lpm,kw/shaft_kw))
    return q/ratio[...,None],kw/ratio


def regulated_drive(torque,speed,shaft_kw,efficiency):
    """Power-only destroking approximation. Preserve opposing torque without recovery."""
    if shaft_kw<=0 or not 0<efficiency<=1:
        raise ValueError("Invalid engine or pump")
    watts=torque*speed
    capacity=1000*shaft_kw*efficiency
    fraction=capacity/max(capacity,np.maximum(watts,0).sum())
    return np.where(watts>0,torque*fraction,torque)
