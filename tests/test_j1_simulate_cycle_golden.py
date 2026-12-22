"""Golden-output regression of the DEFAULT simulate_cycle path (tools/j1_retime.py).

Guards the controller hook: with no controller given, every summary value must stay as it was.
The values below were produced by the code at HEAD 60b07ca (before any hook), rtol 1e-9.
Both cases are short: the dig and lift_swing segments only. BLAS is pinned to one thread: the
thread count alone moves some values by a few 1e-8.
"""

import numpy as np
import pytest
from threadpoolctl import threadpool_limits

from dx300sim.j1_cycle_env import CycleEnv
from tools.j1_retime import RetimedReference, retime_config, simulate_cycle, strict_supply

GOLDEN_HEAD = "60b07ca"
# Keys added after the golden values. The last five come from master (exact sign-crossing quadrature).
P1_KEYS = {
    "actuator_work_kJ",
    "actuator_negative_kJ",
    "payload_lift_kJ",
    "gross_exact_kJ",
    "negative_exact_kJ",
    "net_exact_kJ",
    "recovered_kJ",
    "quad_bias_J",
}


def short_reference(cfg, after_dig_s):
    """Dig and lift_swing only; after_dig_s cuts the lift short (None keeps it whole)."""
    ref = RetimedReference(CycleEnv(cfg).ref, factor=1.0, segments=("dig",))
    ref.segments = ref.segments[:2]
    ref.T = ref.segments[-1]["t_end"]
    if after_dig_s is not None:
        ref.T = ref.segments[0]["t_end"] + after_dig_s
    return ref


def run_case(name):
    cfg = retime_config()
    if name == "plain":
        return simulate_cycle(
            cfg,
            short_reference(cfg, after_dig_s=1.0),
            cartesian=True,
        )
    return simulate_cycle(
        cfg,
        short_reference(cfg, after_dig_s=None),
        cartesian=True,
        supply=strict_supply(eff=0.85, aux_kw=10.0, share=True),
        target_payload_kg=400.0,
        soil_after_stop=True,
        post_stop_mode="zoh",
    )


def leaves(value, path=""):
    """Flatten a summary to {path: leaf}."""
    if isinstance(value, dict):
        out = {}
        for key, item in value.items():
            out.update(leaves(item, f"{path}/{key}"))
        return out
    if isinstance(value, (list, tuple)):
        return leaves(dict(enumerate(value)), path)
    if isinstance(value, np.generic):
        value = value.item()
    return {path: value}


GOLDEN = {'plain': {'/feasible': False,
           '/strict_feasible': None,
           '/strict_error': None,
           '/method': 'Radau',
           '/cartesian': True,
           '/target_payload_kg': None,
           '/target_reached': None,
           '/fill_stop_s': None,
           '/stop_ramp_s': None,
           '/contact_ms': 50.0,
           '/cycle_s': 4.75,
           '/dig_s': 3.7582593202564607,
           '/payload_kg': 630.9376549905377,
           '/gross_kJ': 177.21941640408468,
           '/negative_kJ': 3.4301881844436597,
           '/loss_kJ': 0.2744494228758058,
           '/specific_kJ_per_kg': 0.28088261177999035,
           '/residual_J': 6.767264216414333,
           '/peak_lpm': 600.6336106155304,
           '/peak_powered_lpm': 588.0277229806926,
           '/peak_makeup_lpm': 371.1059236700834,
           '/first_over_494_s': 0.895,
           '/excess_L': 0.8019100290671868,
           '/peak_bank1_lpm': 230.31865244487204,
           '/peak_bank2_lpm': 429.1898567323299,
           '/peak_disp_cc_rev': 158.06147647777115,
           '/peak_ind_kw': 102.12402031433234,
           '/peak_common_kw': 118.29361838455397,
           '/peak_bank_kw': 118.29361838455398,
           '/peak_link_ratio': 0.6155825968770411,
           '/peak_pin_mismatch_Nm': 0.0,
           '/clipped_samples': 0,
           '/rms_boom_rad': 0.01759129800926991,
           '/peak_boom_deg': 2.5982993879735856,
           '/terminal_boom_rad': 0.04534887927269263,
           '/segments/dig/peak_lpm': 600.6336106155304,
           '/segments/dig/peak_bank_lpm': 429.1898567323299,
           '/segments/dig/peak_ind_kw': 102.12402031433234,
           '/segments/dig/peak_com_kw': 118.29361838455397,
           '/segments/dig/peak_ratio': 0.4367679834658529,
           '/segments/lift_swing/peak_lpm': 394.30982982962144,
           '/segments/lift_swing/peak_bank_lpm': 230.31865244487204,
           '/segments/lift_swing/peak_ind_kw': 56.34968061075109,
           '/segments/lift_swing/peak_com_kw': 89.23701529705997,
           '/segments/lift_swing/peak_ratio': 0.6155825968770411},
 'after_stop_zoh': {'/soil_exit_s': 1.9500000000000002,
                    '/post_stop_soil_kJ': 16.782662590879745,
                    '/post_stop_payload_change_kg': 0.0,
                    '/share/total_time_lost_s': 0.6911519813266327,
                    '/share/min_scale': 0.45417446099433506,
                    '/share/max_overshoot_pct': 120.17970755349738,
                    '/share/share_feasible': True,
                    '/share/per_segment/dig/time_lost_s': 0.0001595027876884646,
                    '/share/per_segment/dig/min_scale': 0.9950708280609264,
                    '/share/per_segment/lift_swing/time_lost_s': 0.6909924785389442,
                    '/share/per_segment/lift_swing/min_scale': 0.45417446099433506,
                    '/post_stop_mode': 'zoh',
                    '/post_stop_veps': None,
                    '/post_stop_reversals': 18,
                    '/surface_crossings': None,
                    '/surface_jump_max_kN': None,
                    '/feasible': False,
                    '/strict_feasible': False,
                    '/strict_error': None,
                    '/method': 'Radau',
                    '/cartesian': True,
                    '/target_payload_kg': 400.0,
                    '/target_reached': True,
                    '/fill_stop_s': 1.05,
                    '/stop_ramp_s': None,
                    '/contact_ms': 50.0,
                    '/cycle_s': 6.6000000000000005,
                    '/dig_s': 1.05,
                    '/payload_kg': 407.0918909924444,
                    '/gross_kJ': 280.9685081664507,
                    '/negative_kJ': 50.608862359602355,
                    '/loss_kJ': 1.7075714975649123,
                    '/specific_kJ_per_kg': 0.6901844875403461,
                    '/residual_J': -100.27141044233576,
                    '/peak_lpm': 1087.6877553142772,
                    '/peak_powered_lpm': 765.7454583678281,
                    '/peak_makeup_lpm': 588.3273729906723,
                    '/first_over_494_s': 0.895,
                    '/excess_L': 5.687243658979001,
                    '/peak_bank1_lpm': 462.1164129759114,
                    '/peak_bank2_lpm': 625.5713423383658,
                    '/peak_disp_cc_rev': 286.2336198195466,
                    '/peak_ind_kw': 88.87319320674379,
                    '/peak_common_kw': 209.40956678948066,
                    '/peak_bank_kw': 143.27119234415454,
                    '/peak_link_ratio': 0.792309566079956,
                    '/peak_pin_mismatch_Nm': 0.0,
                    '/clipped_samples': 1852,
                    '/rms_boom_rad': 0.08695690367964284,
                    '/peak_boom_deg': 6.462914374929461,
                    '/terminal_boom_rad': 0.030748801086356026,
                    '/segments/dig/peak_lpm': 496.4470729813751,
                    '/segments/dig/peak_bank_lpm': 360.40979960735825,
                    '/segments/dig/peak_ind_kw': 88.87319320674379,
                    '/segments/dig/peak_com_kw': 102.05183809942515,
                    '/segments/dig/peak_ratio': 0.38064378455781867,
                    '/segments/lift_swing/peak_lpm': 1087.6877553142772,
                    '/segments/lift_swing/peak_bank_lpm': 625.5713423383658,
                    '/segments/lift_swing/peak_ind_kw': 64.62398575550499,
                    '/segments/lift_swing/peak_com_kw': 209.40956678948066,
                    '/segments/lift_swing/peak_ratio': 0.792309566079956}}


@pytest.mark.parametrize("name", ["plain", "after_stop_zoh"])
def test_default_summary_matches_golden(name):
    with threadpool_limits(limits=1):
        got = leaves(run_case(name))
    want = GOLDEN[name]
    # every golden key keeps its value; the only new keys are the P1 outputs (actuator and payload-lift work)
    assert set(want) <= set(got)
    assert {k.split("/")[1] for k in set(got) - set(want)} == P1_KEYS
    for key, expected in want.items():
        if isinstance(expected, float):
            np.testing.assert_allclose(got[key], expected, rtol=1e-9, atol=0, err_msg=key)
        else:
            assert got[key] == expected, key
