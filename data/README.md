# Data

Raw data is not stored in git. This page says how to get each source. Licences and sizes are in `docs/DATA_CARD.md`.

## BROAD (attitude truth)

Downloaded by `run_all` inside MATLAB Online into `tempdir`, from the `data_mat/` folder of github.com/dlaidig/broad at a pinned commit (166 MB, 39 files). Licence CC BY 4.0; cite Laidig et al., Data 6(7), 2021.

## TUM VI (Allan analysis and attitude truth for one IMU)

Downloaded by `run_all` inside MATLAB Online into `tempdir` from TUM's server, `cdn2.vision.in.tum.de/tumvi`. Only the bytes needed are fetched, with HTTP range requests (`fuse.util.download` with a range):

- Static recording `imu_static/dataset-calib-imu-static2.npy` (a BMI160 at rest for 111 h, 4.8 GB in all): the first 12 h 10 min, about 560 MB (quick run: 25 min, about 19 MB).
- Room sequences `exported/euroc/512_16/dataset-room1_512_16.tar` to `dataset-room6_512_16.tar` (1.3 to 1.6 GB each, almost all camera images): the last 16 MiB of each, which hold `dso/imu.txt`, `dso/gt_imu.csv` and `dso/cam0/times.txt`. Only those three files are kept.

Licence CC BY 4.0; cite Schubert, Goll, Demmel, Usenko, Stueckler, Cremers, "The TUM VI Benchmark for Evaluating Visual-Inertial Odometry", IROS 2018.

## UTIAS multi-robot dataset (real check for the robot filter)

Downloaded by `run_all` inside MATLAB Online into `tempdir` from the dataset page, asrl.utias.utoronto.ca/datasets/mrclam (about 74 MB for all 9 datasets). The page states no licence: the files are never copied into this repository or a release, and every result from them cites Leung, Halpern, Barfoot, Liu, "The UTIAS multi-robot cooperative localization and mapping dataset", IJRR 30(8), 2011.

## Simulated runs

Made by the code at run time with fixed seeds. Nothing to download.
