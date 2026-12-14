"""Runs OpenRocket on an .ork file and collects the quantities compared with this model."""

import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from acs5_aero.errors import AeroError

JAR_ENV = "ACS5_OPENROCKET_JAR"
DEFAULT_JAR = Path.home() / ".cache/acs5/OpenRocket-24.12.jar"
CD_MACHS = (0.1, 0.3)
CNA_MACH = 0.3


@dataclass(frozen=True)
class OrResult:
    """OpenRocket's values: CNa per rad on its reference area, motor-off CD at site altitude by Mach."""

    cna: float
    x_cp_m: float
    cd_by_mach: dict[float, float]
    mass_kg: float
    x_cg_m: float
    burnout_speed_mps: float
    apogee_m: float


def default_jar_path() -> Path:
    """OpenRocket jar from ACS5_OPENROCKET_JAR, else the user cache location."""
    return Path(os.environ.get(JAR_ENV, DEFAULT_JAR))


def run_openrocket(ork_path: Path, jar_path: Path, motor_file: Path) -> OrResult:
    """Evaluate and fly the first simulation of an .ork file, with motor_file replacing its motor."""
    # orhelper starts a JVM, which can happen only once per Python process.
    import orhelper
    from orhelper import FlightDataType, FlightEvent

    with orhelper.OpenRocketInstance(str(jar_path), log_level="ERROR") as instance:
        core = instance.openrocket_core
        helper = orhelper.Helper(instance)
        doc = helper.load_doc(str(ork_path))
        if doc.getSimulationCount() < 1:
            raise AeroError(f"{ork_path}: no simulation")
        sim = doc.getSimulation(0)
        config = doc.getRocket().getFlightConfiguration(sim.getFlightConfigurationId())
        if not config.hasMotors():
            raise AeroError(f"{ork_path}: OpenRocket found no motor for the simulated configuration")
        motor = _load_motor(core, motor_file)
        for mount in config.getActiveMotors():
            mount.setMotor(motor)

        launch = core.masscalc.MassCalculator.calculateLaunch(config)
        air = core.models.atmosphere.ExtendedISAModel().getConditions(sim.getOptions().getLaunchAltitude())

        def forces(mach: float) -> Any:
            conditions = core.aerodynamics.FlightConditions(config)
            conditions.setAtmosphericConditions(air)
            conditions.setMach(mach)
            conditions.setAOA(0.0)
            return core.aerodynamics.BarrowmanCalculator().getAerodynamicForces(
                config, conditions, core.logging.WarningSet()
            )

        helper.run_simulation(sim)
        events = helper.get_events(sim)
        if FlightEvent.BURNOUT not in events:
            raise AeroError(f"{ork_path}: OpenRocket simulation has no burnout event")
        series = helper.get_timeseries(
            sim,
            [
                FlightDataType.TYPE_TIME,
                FlightDataType.TYPE_VELOCITY_TOTAL,
                FlightDataType.TYPE_MACH_NUMBER,
                FlightDataType.TYPE_ALTITUDE,
            ],
        )
        t = np.asarray(series[FlightDataType.TYPE_TIME])
        t_burnout = events[FlightEvent.BURNOUT][0]

        def at_burnout(kind: Any) -> float:
            return float(np.interp(t_burnout, t, np.asarray(series[kind])))

        burnout_mach = at_burnout(FlightDataType.TYPE_MACH_NUMBER)
        stability = forces(CNA_MACH)
        # OpenRocket stores CNa as the weight of the CP coordinate.
        return OrResult(
            cna=float(stability.getCP().weight),
            x_cp_m=float(stability.getCP().x),
            cd_by_mach={m: float(forces(m).getCD()) for m in (*CD_MACHS, burnout_mach)},
            mass_kg=float(launch.getMass()),
            x_cg_m=float(launch.getCM().x),
            burnout_speed_mps=at_burnout(FlightDataType.TYPE_VELOCITY_TOTAL),
            apogee_m=float(np.nanmax(series[FlightDataType.TYPE_ALTITUDE])),
        )


def _load_motor(core: Any, path: Path) -> Any:
    import jpype

    stream = jpype.JClass("java.io.FileInputStream")(str(path))
    try:
        builders = list(core.file.motor.GeneralMotorLoader().load(stream, Path(path).name))
    finally:
        stream.close()
    if len(builders) != 1:
        raise AeroError(f"{path}: expected one motor, OpenRocket read {len(builders)}")
    return builders[0].build()
