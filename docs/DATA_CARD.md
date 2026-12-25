# Data card

No recorded data is used. This card lists the outside numbers the simulation rests on.

## Vehicle parameters

- **Source:** PX4-gazebo-models, `models/x500_base/model.sdf` and `models/x500/model.sdf`, https://github.com/PX4/PX4-gazebo-models (read 2026-12-25 on the main branch at commit `46f42e7b39d300af2cbe395f1a4a8424a78e5a23`; every value in `config/vehicle.json` was checked against that commit).
- **Licence:** BSD-3-Clause.
- **Used:** base mass, inertia, rotor link masses and positions, rotor turning directions, motor time constants, maximum rotor speed, motor constant, moment constant, rotor drag coefficient (`config/vehicle.json`).
- **Not stated in the source:** units. SI units are assumed.
- **How they are used:** checked in the source of the Gazebo multicopter motor model (thrust formula, rotor speed limit, reaction torque, drag form); see `docs/RESEARCH_LOG.md`, section 6.

## Wind model

- **Source:** MIL-F-8785C (5 November 1980), as documented on the MathWorks Aerospace Blockset pages "Dryden Wind Turbulence Model (Continuous)" and "Discrete Wind Gust Model" (R2026b, read 2026-12-25). The toolbox itself is not used; the forms are coded from the equations.
- **Used:** the low-altitude Dryden scale lengths, intensities and shaping filters; the 1-cosine gust shape.
- **Checked:** the wind speeds at 20 ft (15, 30 and 45 knots for light, moderate and severe) were read on the page. Its equations came through as flattened text, so the forms in `docs/01_theory.md` are also checked by tests: each filter's variance is `sigma^2` and its spectrum equals the MIL-F-8785C form (`tests/TestWind.m`).
