"""Exception hierarchy of acs5_aero."""


class AeroError(Exception):
    """Base class of all acs5_aero errors."""


class RocketFileError(AeroError):
    """Rocket file is malformed or contains implausible values."""


class MachOutOfRange(AeroError):
    """Aerodynamic coefficients requested outside the supported Mach range."""


class DesignError(AeroError):
    """The rocket design makes a mission check impossible to evaluate, e.g. it is statically unstable."""
