# Data

This project uses no recorded data. Everything is simulated.

The only outside inputs are the vehicle parameters in `config/vehicle.json`, copied from PX4's x500 simulation model (`PX4-gazebo-models`, BSD-3-Clause), and the wind model forms in `config/wind.json`, taken from MIL-F-8785C as documented by MathWorks. Sources and licences are in `docs/DATA_CARD.md`.

Nothing needs to be downloaded by hand. For the README pictures only, the run itself downloads PX4's x500 model files and two photos (about 34 MB) into `tempdir`; sources and hashes are in `config/visuals.json`.
