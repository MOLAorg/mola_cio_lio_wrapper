# Third-party notices

This repository is a [MOLA](https://github.com/MOLAorg/mola) wrapper around **CIO-LIO**
(Covariance Informed Optimization LiDAR-Inertial Odometry). The code under `third_party/`
is vendored from the upstream projects below. None of it is original work of this
repository's author, and none of it was modified.

## CIO-LIO

- Upstream: https://github.com/Cionix90/cio_lio
- Commit pinned: `3083a51293d3d01a426846fd475d25a8ef3f6274` (2026-11-29)
- License: **Apache-2.0** for CIO-LIO, Copyright (c) 2026 Jacopo Cioni. CIO-LIO is a fork
  of [RKO-LIO](https://github.com/PRBonn/rko_lio) (MIT, Copyright (c) 2025-2026 Meher V.R.
  Malladi), and the portions derived from it stay available under the MIT License; it also
  contains code from KISS-ICP (MIT) received through RKO-LIO. Each source file states its
  licenses in its header (`SPDX-License-Identifier`).
- Vendored: `third_party/cio_lio/cio_lio_map/{include,src}` and
  `third_party/cio_lio/cio_lio_core/{include,src}`, **unmodified**, with upstream's
  `LICENSE`, `NOTICE` and `THIRD_PARTY_LICENSES.md` (the MIT texts) next to them.
- Not vendored: the ROS 2 node, the Python package, the tests, the docs and the CI files.
  `core/src/Driver.cpp` (this repository's own code) feeds the vendored libraries the way
  upstream's offline `cio_lio_bench` does (IMU buffered, each scan registered with the
  samples older than its latest point), so no upstream source had to change.

## Bonxai

- Upstream: https://github.com/facontidavide/Bonxai (a git submodule of CIO-LIO, at
  `9525dba892b98ca3fbc263cb12abcebb07c29068`)
- License: **MPL-2.0**, Copyright Contributors to the Bonxai Project (with parts Copyright
  Contributors to the OpenVDB Project). Full text in `third_party/bonxai_core/LICENSE`.
- Vendored: the header-only `bonxai_core/include/bonxai/` only, **unmodified**.

## Sophus

- Upstream: https://github.com/strasdat/Sophus, tag `1.24.6` (the version CIO-LIO fetches
  with CMake >= 3.24).
- License: **MIT**, Copyright (c) 2011-2017 Hauke Strasdat, 2012-2017 Steven Lovegrove.
  Full text in `third_party/Sophus/LICENSE.txt`.
- Vendored: the headers under `sophus/`, **unmodified**, without the Ceres bindings and
  the test macros. Built with `SOPHUS_USE_BASIC_LOGGING` (no fmt), as upstream does.

## Licensing note

Apache-2.0, MIT and MPL-2.0 (which carries no "Incompatible With Secondary Licenses"
notice here) are all compatible with combination into this repository's GPL-3.0 work.
