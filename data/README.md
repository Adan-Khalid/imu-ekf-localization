# Data

Raw data is not stored in git. This page says how to get each source. Licences and sizes are in `docs/DATA_CARD.md`.

## BROAD (attitude truth)

Downloaded by `run_all` inside MATLAB Online into `tempdir`, from the `data_mat/` folder of github.com/dlaidig/broad at a pinned commit (166 MB, 39 files). Licence CC BY 4.0; cite Laidig et al., Data 6(7), 2021.

## Phone recordings (MATLAB Mobile)

Recorded with the MATLAB Mobile app, which saves each log as a `.mat` file in `MATLAB Drive/MobileSensorData`. The phone studies read four logs with fixed names (`config/phone.json`); a study whose log is missing is reported as SKIPPED.

1. In MATLAB Mobile, open Sensors, choose to log (not stream), and turn on Acceleration, Angular Velocity and Magnetic Field. Leave position off. Set the highest sample rate the app offers and keep the screen on during every log.
2. Make a 10 s test log with the phone flat, screen up, and load it in MATLAB Online: `fuse.data.read_phone` must find the timetables `Acceleration` and `AngularVelocity`, and the z acceleration must read about +9.8 m/s^2.
3. `imuekf_static.mat`: the phone flat on a table that nobody touches, for at least 2 hours (the length comes from `design/design_calculations.m`).
4. `imuekf_yaw.mat`: phone flat, a few turns of 90 degrees about the vertical against the edge of a box, with at least 3 s of rest before and after each turn.
5. `imuekf_tilt.mat`: the phone laid on different faces of a rectangular box, with at least 3 s of rest on each face.
6. `imuekf_free.mat`: free hand motion for about a minute, starting and ending at rest on the table.

Rename each log in MATLAB Drive to the name above. The logs hold sensor readings only and are not part of this repository.

## UTIAS multi-robot dataset (real check for the robot filter)

Downloaded by `run_all` inside MATLAB Online into `tempdir` from the dataset page, asrl.utias.utoronto.ca/datasets/mrclam (about 74 MB for all 9 datasets). The page states no licence: the files are never copied into this repository or a release, and every result from them cites Leung, Halpern, Barfoot, Liu, "The UTIAS multi-robot cooperative localization and mapping dataset", IJRR 30(8), 2011.

## Simulated runs

Made by the code at run time with fixed seeds. Nothing to download.
