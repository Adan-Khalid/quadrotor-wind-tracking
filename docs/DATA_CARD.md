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

## Files used only for the pictures

The animation and the social preview start from three outside sources, listed with their address, size and hash in `config/visuals.json`. The run downloads them into a cache folder under `tempdir` and stops if a file does not match its recorded size and hash (`quadwind.report.visual_resources`). None of them is stored in this repository, and none of them feeds any number.

| What | Source | Licence | Used for |
|---|---|---|---|
| x500 simulator model: `model.sdf`, frame, motor and propeller meshes (COLLADA and STL), carbon texture | [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models), `models/x500_base`, commit `46f42e7b39d300af2cbe395f1a4a8424a78e5a23` (the same commit as the vehicle parameters) | BSD-3-Clause, Copyright (c) 2022, Rudis Laboratories | the drone drawn in the animation and the preview, every part placed by the poses in `model.sdf` |
| Aerial Grass Rock, by Rob Tuytel (photo of grass and rock from above, 15 m wide, 2k diffuse JPG) | [Poly Haven](https://polyhaven.com/a/aerial_grass_rock) | CC0 | the ground under the path in the animation, at true scale |
| Kloofendal 48d Partly Cloudy, by Greg Zaal (360 degree photo of a hilltop, tonemapped JPG) | [Poly Haven](https://polyhaven.com/a/kloofendal_48d_partly_cloudy) | CC0 | the background of the social preview (a 97 by 48 degree crop around the horizon, darkened towards the left for the text) |

The photos are scenery: the flight is simulated, not flown at either place.
