import math
from dataclasses import replace

import numpy as np
import pytest

from acs5_aero.errors import AeroError
from acs5_aero.mass import MassProps, dry_mass_props, mass_props, nose_profile
from acs5_aero.motor import Motor
from acs5_aero.rocket import FinSet, MassOverride, PointMass, Rocket


def _bare(rocket: Rocket) -> Rocket:
    """Rocket whose structure has zero density and no point masses."""
    return replace(
        rocket,
        nose=replace(rocket.nose, density_kgm3=0.0),
        body=replace(rocket.body, density_kgm3=0.0),
        tail=replace(rocket.tail, density_kgm3=0.0),
        canards=replace(rocket.canards, fins=replace(rocket.canards.fins, density_kgm3=0.0)),
        masses=(),
        mass_override=None,
    )


def _tube_only(rocket: Rocket) -> Rocket:
    bare = _bare(rocket)
    return replace(bare, body=replace(bare.body, density_kgm3=1850.0))


def _tube_closed_form(rocket: Rocket) -> MassProps:
    """Outer solid cylinder minus the inner one."""
    b = rocket.body
    ro = b.diameter_m / 2
    ri = ro - b.wall_thickness_m

    def solid(r: float) -> tuple[float, float, float]:
        m = b.density_kgm3 * math.pi * r**2 * b.length_m
        return m, m * r**2 / 2, m * (r**2 / 4 + b.length_m**2 / 12)

    (mo, ixx_o, iyy_o), (mi, ixx_i, iyy_i) = solid(ro), solid(ri)
    return MassProps(
        mass_kg=mo - mi,
        x_cg_m=rocket.nose.length_m + b.length_m / 2,
        ixx_kgm2=ixx_o - ixx_i,
        iyy_kgm2=iyy_o - iyy_i,
    )


def test_single_tube(simple_rocket: Rocket) -> None:
    rocket = _tube_only(simple_rocket)
    expected = _tube_closed_form(rocket)
    p = dry_mass_props(rocket)
    assert p.mass_kg == pytest.approx(expected.mass_kg, rel=1e-12)
    assert p.x_cg_m == pytest.approx(0.30 + 1.50 / 2, rel=1e-12)
    assert p.ixx_kgm2 == pytest.approx(expected.ixx_kgm2, rel=1e-12)
    assert p.iyy_kgm2 == pytest.approx(expected.iyy_kgm2, rel=1e-12)


def _nose_only(rocket: Rocket, shape: str) -> Rocket:
    bare = _bare(rocket)
    return replace(bare, nose=replace(rocket.nose, shape=shape))


def test_thin_cone_shell_cg_at_two_thirds(simple_rocket: Rocket) -> None:
    rocket = _nose_only(simple_rocket, "cone")
    rocket = replace(rocket, nose=replace(rocket.nose, wall_thickness_m=1e-4))
    p = dry_mass_props(rocket)
    assert p.x_cg_m == pytest.approx(2 / 3 * simple_rocket.nose.length_m, rel=0.005)


def test_cone_shell_at_mid_wall_radius(simple_rocket: Rocket) -> None:
    n = simple_rocket.nose
    radius = simple_rocket.body.diameter_m / 2
    t, length = n.wall_thickness_m, n.length_m
    # mid-wall surface radius R x / L - t/2 is a cone with apex at x0 and base radius rm
    rm = radius - t / 2
    x0 = t / 2 * length / radius
    lc = length - x0
    m = n.density_kgm3 * t * math.pi * rm * math.hypot(rm, lc)
    p = dry_mass_props(_nose_only(simple_rocket, "cone"))
    assert p.mass_kg == pytest.approx(m, rel=1e-3)
    assert p.x_cg_m == pytest.approx(x0 + 2 * lc / 3, rel=1e-3)
    assert p.ixx_kgm2 == pytest.approx(m * rm**2 / 2, rel=1e-3)
    # thin cone shell about its CG: E[r^2]/2 = rm^2/4, axial variance lc^2/18
    assert p.iyy_kgm2 == pytest.approx(m * (rm**2 / 4 + lc**2 / 18), rel=1e-3)


@pytest.mark.parametrize("shape", ["cone", "ogive", "vonkarman"])
def test_nose_profile_end_points(simple_rocket: Rocket, shape: str) -> None:
    nose = replace(simple_rocket.nose, shape=shape)
    radius = simple_rocket.body.diameter_m / 2
    r = nose_profile(nose, radius, np.array([0.0, nose.length_m]))
    assert r[0] == pytest.approx(0.0, abs=1e-12)
    assert r[1] == pytest.approx(radius, rel=1e-12)


def test_ogive_shell_against_fine_integral(simple_rocket: Rocket) -> None:
    n = simple_rocket.nose
    radius = simple_rocket.body.diameter_m / 2
    t, length = n.wall_thickness_m, n.length_m
    rho = (radius**2 + length**2) / (2 * radius)
    x = np.linspace(0.0, length, 400_001)
    u = length - x
    r = np.sqrt(rho**2 - u**2) + radius - rho
    slope = u / np.sqrt(rho**2 - u**2)
    d_area = 2 * math.pi * np.clip(r - t / 2, 0.0, None) * np.sqrt(1 + slope**2)
    area = np.trapezoid(d_area, x)
    p = dry_mass_props(_nose_only(simple_rocket, "ogive"))
    assert p.mass_kg == pytest.approx(n.density_kgm3 * t * area, rel=1e-3)
    assert p.x_cg_m == pytest.approx(np.trapezoid(x * d_area, x) / area, rel=1e-3)


@pytest.mark.parametrize("shape", ["ogive", "vonkarman"])
def test_curved_noses_are_fuller_than_cone(simple_rocket: Rocket, shape: str) -> None:
    cone = dry_mass_props(_nose_only(simple_rocket, "cone"))
    curved = dry_mass_props(_nose_only(simple_rocket, shape))
    assert curved.mass_kg > cone.mass_kg
    assert 0.0 < curved.x_cg_m < cone.x_cg_m


def test_two_point_masses(simple_rocket: Rocket) -> None:
    rocket = replace(
        _bare(simple_rocket),
        masses=(
            PointMass(name="a", mass_kg=1.0, x_m=0.0, shape="point"),
            PointMass(name="b", mass_kg=1.0, x_m=2.0, shape="point"),
        ),
    )
    p = dry_mass_props(rocket)
    assert p.mass_kg == pytest.approx(2.0)
    assert p.x_cg_m == pytest.approx(1.0)
    assert p.ixx_kgm2 == pytest.approx(0.0, abs=1e-15)
    assert p.iyy_kgm2 == pytest.approx(2.0)


def test_cylinder_and_box_own_inertia(simple_rocket: Rocket) -> None:
    cyl = PointMass(name="c", mass_kg=2.0, x_m=1.0, shape="cylinder", radius_m=0.04, length_m=0.3)
    box = PointMass(
        name="b", mass_kg=3.0, x_m=1.0, shape="box", length_m=0.2, width_m=0.06, height_m=0.04
    )
    p = dry_mass_props(replace(_bare(simple_rocket), masses=(cyl, box)))
    ixx = 2.0 * 0.04**2 / 2 + 3.0 * (0.06**2 + 0.04**2) / 12
    iyy_box_y = 3.0 * (0.2**2 + 0.04**2) / 12
    iyy_box_z = 3.0 * (0.2**2 + 0.06**2) / 12
    iyy = 2.0 * (3 * 0.04**2 + 0.3**2) / 12 + (iyy_box_y + iyy_box_z) / 2
    assert p.x_cg_m == pytest.approx(1.0)
    assert p.ixx_kgm2 == pytest.approx(ixx, rel=1e-12)
    assert p.iyy_kgm2 == pytest.approx(iyy, rel=1e-12)


def _tail_only(rocket: Rocket, tail: FinSet) -> Rocket:
    return replace(_bare(rocket), tail=tail)


def test_rectangular_fin_set(simple_rocket: Rocket) -> None:
    c, s, tau, rho, x_le, n = 0.12, 0.08, 0.003, 1850.0, 1.6, 4
    tail = replace(
        simple_rocket.tail,
        count=n,
        root_chord_m=c,
        tip_chord_m=c,
        span_m=s,
        sweep_m=0.0,
        thickness_m=tau,
        x_root_le_m=x_le,
        density_kgm3=rho,
    )
    r = simple_rocket.body.diameter_m / 2
    m_fin = rho * c * s * tau
    # radial second moment of one fin: centroid at r + s/2, plus span variance s^2/12
    rho2 = (r + s / 2) ** 2 + s**2 / 12
    p = dry_mass_props(_tail_only(simple_rocket, tail))
    assert p.mass_kg == pytest.approx(n * m_fin, rel=1e-12)
    assert p.x_cg_m == pytest.approx(x_le + c / 2, rel=1e-12)
    assert p.ixx_kgm2 == pytest.approx(n * m_fin * rho2, rel=1e-12)
    # four fins at 0/90/180/270 deg: sum of sin^2 over fins = n/2
    assert p.iyy_kgm2 == pytest.approx(n * m_fin * c**2 / 12 + n / 2 * m_fin * rho2, rel=1e-12)


def _triangle_moments(
    p1: tuple[float, float], p2: tuple[float, float], p3: tuple[float, float]
) -> np.ndarray:
    """Area, first moments (x, y) and second moments (xx, yy) of a triangle."""
    (x1, y1), (x2, y2), (x3, y3) = p1, p2, p3
    a = abs((x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1)) / 2
    return np.array(
        [
            a,
            a * (x1 + x2 + x3) / 3,
            a * (y1 + y2 + y3) / 3,
            a / 6 * (x1**2 + x2**2 + x3**2 + x1 * x2 + x2 * x3 + x3 * x1),
            a / 6 * (y1**2 + y2**2 + y3**2 + y1 * y2 + y2 * y3 + y3 * y1),
        ]
    )


def test_swept_trapezoid_fin_set(simple_rocket: Rocket) -> None:
    t = simple_rocket.tail
    cr, ct, s, xs, x_le = t.root_chord_m, t.tip_chord_m, t.span_m, t.sweep_m, t.x_root_le_m
    radius = simple_rocket.body.diameter_m / 2
    area = (cr + ct) * s / 2
    x_c = (xs * (cr + 2 * ct) + cr**2 + cr * ct + ct**2) / (3 * (cr + ct))
    a, sx, sy, sxx, syy = _triangle_moments((x_le, 0.0), (x_le + cr, 0.0), (x_le + xs + ct, s)) + (
        _triangle_moments((x_le, 0.0), (x_le + xs + ct, s), (x_le + xs, s))
    )
    areal = t.density_kgm3 * t.thickness_m
    radial = areal * (radius**2 * a + 2 * radius * sy + syy)
    axial = areal * (sxx - sx**2 / a)
    p = dry_mass_props(_tail_only(simple_rocket, t))
    assert a == pytest.approx(area, rel=1e-12)
    assert p.mass_kg == pytest.approx(t.count * areal * area, rel=1e-12)
    assert p.x_cg_m == pytest.approx(x_le + x_c, rel=1e-12)
    assert p.ixx_kgm2 == pytest.approx(t.count * radial, rel=1e-12)
    assert p.iyy_kgm2 == pytest.approx(t.count * axial + t.count / 2 * radial, rel=1e-12)


def test_propellant_burns_off_and_cg_moves_forward(simple_rocket: Rocket, k360: Motor) -> None:
    full = mass_props(simple_rocket, k360, 0.0)
    empty = mass_props(simple_rocket, k360, k360.burn_time_s)
    assert full.mass_kg - empty.mass_kg == pytest.approx(k360.propellant_mass_kg, rel=1e-12)
    assert empty.x_cg_m < full.x_cg_m


def test_motor_adds_casing_and_propellant_as_cylinder(simple_rocket: Rocket, k360: Motor) -> None:
    x_motor = simple_rocket.motor_x_aft_m - k360.length_m / 2
    ballast = PointMass(name="ballast", mass_kg=1.0, x_m=x_motor, shape="point")
    rocket = replace(_bare(simple_rocket), masses=(ballast,))
    t = 1.0
    m = k360.total_mass_kg - k360.propellant_mass_kg + k360.propellant_mass(t)
    r = k360.diameter_m / 2
    p = mass_props(rocket, k360, t)
    assert p.mass_kg == pytest.approx(1.0 + m, rel=1e-12)
    assert p.x_cg_m == pytest.approx(x_motor, rel=1e-12)
    assert p.ixx_kgm2 == pytest.approx(m * r**2 / 2, rel=1e-12)
    assert p.iyy_kgm2 == pytest.approx(m * (3 * r**2 + k360.length_m**2) / 12, rel=1e-12)


def test_dry_mass_excludes_motor(simple_rocket: Rocket, k360: Motor) -> None:
    dry = dry_mass_props(simple_rocket)
    wet = mass_props(simple_rocket, k360, 0.0)
    assert wet.mass_kg - dry.mass_kg == pytest.approx(k360.total_mass_kg, rel=1e-12)


def test_override_scales_inertia_and_keeps_it_about_the_shifted_cg(simple_rocket: Rocket) -> None:
    tube = _tube_only(simple_rocket)
    base = _tube_closed_form(tube)
    m_new, x_new = 2.0, 1.2
    k = m_new / base.mass_kg
    p = dry_mass_props(replace(tube, mass_override=MassOverride(dry_mass_kg=m_new, dry_x_cg_m=x_new)))
    assert p.mass_kg == pytest.approx(m_new, rel=1e-12)
    assert p.x_cg_m == pytest.approx(x_new, rel=1e-12)
    assert p.ixx_kgm2 == pytest.approx(k * base.ixx_kgm2, rel=1e-12)
    assert p.iyy_kgm2 == pytest.approx(k * base.iyy_kgm2, rel=1e-12)


def test_massless_rocket_rejected(simple_rocket: Rocket) -> None:
    with pytest.raises(AeroError):
        dry_mass_props(_bare(simple_rocket))


def test_motor_front_ahead_of_body_rejected(simple_rocket: Rocket, k360: Motor) -> None:
    rocket = replace(simple_rocket, motor_x_aft_m=0.50)
    with pytest.raises(AeroError, match="motor front end"):
        mass_props(rocket, k360, 0.0)
