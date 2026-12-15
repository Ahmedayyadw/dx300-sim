"""Lab 22: sanity checks of the soil cutting force and the bucket-soil model."""
from omegaconf import OmegaConf

from dx300sim import bucket_soil as B
from dx300sim import flex8dof as F
from dx300sim import flex8dof_cycle as Y
from dx300sim import soil as S


def test_fee_zero_out_of_soil_and_grows_with_depth():
    s = S.SOILS["sand"]
    assert S.fee_force(0.0, 45, s)["P"] == 0.0
    p1, p2 = S.fee_force(0.2, 45, s)["P"], S.fee_force(0.4, 45, s)["P"]
    assert abs(p2/p1 - 4.0) < 0.05          # cohesionless soil: P ~ d^2


def test_clay_cuts_harder_than_sand():
    assert S.fee_force(0.3, 45, S.SOILS["clay"])["P"] > S.fee_force(0.3, 45, S.SOILS["sand"])["P"]


def test_bucket_fill_and_force_sum_on_lab21_dig():
    c = OmegaConf.load("configs/21_flex8dof_cycle.yaml")
    ref = Y.Reference(OmegaConf.to_container(c.waypoints), c.reference.vmax, c.reference.amax, c.reference.dwell)
    o = B.dig_forces(ref, F.params(), "sand")
    assert o["V_m3"].max() <= B.BUCKET_CAPACITY_M3 + 1e-9
    assert (o["d"] >= 0).all()
    assert o["F_tot"].max() < 188.3e3           # below the DX300 ISO bucket digging force
