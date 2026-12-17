"""Lab 21 building blocks: cycle reference, multi-joint PD, cycle simulation (no soil forces)."""
import math

import numpy as np

from dx300sim import flex8dof as F
from dx300sim import flex8dof_ctrl as C
from dx300sim import flex8dof_cycle as Y

VMAX = [0.25, 0.30, 0.25, 0.50]
AMAX = [0.25, 0.50, 0.60, 1.00]


def test_reference_reaches_every_waypoint_at_rest():
    wps = [dict(name='a', q_deg=[0, 0, -60, -30], payload=0.0),
           dict(name='b', q_deg=[20, 10, -80, -50], payload=0.0),
           dict(name='c', q_deg=[20, 30, -80, -50], payload=100.0)]
    ref = Y.Reference(wps, VMAX, AMAX, dwell=0.3)
    for seg in ref.segments:
        q, qd = ref(seg['t_end'])
        np.testing.assert_allclose(q, np.radians(wps[seg['index'] + 1]['q_deg']), atol=1e-9)
        np.testing.assert_allclose(qd, 0.0, atol=1e-9)
    q, qd = ref(0.0)
    np.testing.assert_allclose(q, np.radians(wps[0]['q_deg']), atol=1e-12)
    assert ref.segments[0]['payload'] == 0.0 and ref.segments[1]['payload'] == 100.0
    assert ref.T == ref.segments[-1]['t_end']


def test_reference_velocity_is_derivative_of_position():
    wps = [dict(name='a', q_deg=[0, 0, -60, -30], payload=0.0),
           dict(name='b', q_deg=[45, 25, -100, -70], payload=0.0)]
    ref = Y.Reference(wps, VMAX, AMAX, dwell=0.0)
    for t in np.linspace(0.1, ref.T - 0.1, 17):
        e = 1e-6
        num = (ref(t + e)[0] - ref(t - e)[0])/(2*e)
        np.testing.assert_allclose(ref(t)[1], num, atol=1e-5)
        assert np.all(np.abs(ref(t)[1]) <= np.array(VMAX) + 1e-9)


def test_hold_keeps_pose_and_pins_carry_the_weight():
    p = C.setup(payload_kg=0.0, boom_losses=True)
    wps = [dict(name='hold', q_deg=[0, 30, -80, -60], payload=0.0),
           dict(name='hold2', q_deg=[0, 30, -80, -60], payload=0.0)]
    h = Y.run_cycle(p, Y.Reference(wps, VMAX, AMAX, dwell=1.0), Y.CyclePD(p))
    assert np.max(np.abs(np.degrees(h['q'] - h['q'][0]))) < 0.05
    W = 9.81*np.array([2330 + 1050 + 1120, 1050 + 1120, 1120])
    np.testing.assert_allclose(h['joint_vertical_kN'][-1], W/1e3, rtol=2e-3)


def test_short_lift_tracks_respects_relief_and_stores_energy():
    p = C.setup(payload_kg=0.0, boom_losses=True)
    wps = [dict(name='start', q_deg=[0, 0, -80, -60], payload=C.PAYLOAD_FULL_KG),
           dict(name='lift', q_deg=[0, 25, -80, -60], payload=C.PAYLOAD_FULL_KG)]
    ref = Y.Reference(wps, VMAX, AMAX, dwell=3.0)
    h = Y.run_cycle(p, ref, Y.CyclePD(p))
    assert abs(math.degrees(h['q'][-1, 1]) - 25.0) < 0.5                      # reaches the boom target
    assert np.max(np.abs(np.degrees(h['q'][:, 2:] - h['q'][0, 2:]))) < 3.0    # arm, bucket held
    assert np.max(np.abs(h['pressure_bar'][:, :3])) <= 330*1.02                # relief (torque cap, ~1 %)
    s = Y.phase_summary(h, ref)
    assert s[0]['E_drive_kJ'][1] > 100.0                                        # lifting a full bucket
    lift_pe = Y.gravity_work_kJ(p, wps[0]['q_deg'], wps[1]['q_deg'], C.PAYLOAD_FULL_KG)
    assert s[0]['E_drive_kJ'][1] > lift_pe                                      # PE + losses


def test_lowering_returns_energy_as_negative_power():
    p = C.setup(payload_kg=0.0, boom_losses=True)
    wps = [dict(name='up', q_deg=[0, 30, -80, -60], payload=0.0),
           dict(name='down', q_deg=[0, 0, -80, -60], payload=0.0)]
    ref = Y.Reference(wps, VMAX, AMAX, dwell=1.0)
    s = Y.phase_summary(Y.run_cycle(p, ref, Y.CyclePD(p)), ref)
    assert s[0]['E_negative_kJ'][1] > 50.0                                          # gravity drives the boom down
