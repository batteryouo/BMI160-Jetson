# Third-party notices

## Bosch BMI160 SensorAPI

- Upstream: https://github.com/boschsensortec/BMI160_SensorAPI
- Revision: `252ac2859ac1d2010915b7a7cfcbf501d7adfb40`
- Version declared in the source: v3.9.2
- Copyright (c) 2021 Bosch Sensortec GmbH. All rights reserved.
- License: BSD-3-Clause; the complete text is in
  `third_party/BMI160_SensorAPI/LICENSE` in the source distribution and
  `share/licenses/bmi160-jetson/BMI160_SensorAPI/LICENSE` in a CMake installation.
- Vendored files: `bmi160.c`, `bmi160.h`, `bmi160_defs.h`, and `LICENSE`.
- Local modifications to those files: none.

This project vendors a fixed snapshot so builds do not need to download the
driver. Keep platform integration in `src/`, outside the upstream files. The
upstream source headers and license must remain intact. When updating, review the
diff and license, replace the snapshot from a specific commit, and update the
revision and hashes below.

BSD-3-Clause permits source and binary redistribution, including modified and
commercial distributions, subject to its conditions. Source distributions must
retain the copyright notice, conditions, and disclaimer. Binary distributions must
reproduce those notices in documentation or other accompanying materials. Do not
use the copyright holder's or contributors' names to imply endorsement without
prior written permission. A repository URL alone does not meet the notice
requirements. This notice supplements the complete license; it does not replace it.

| File | SHA-256 of the original upstream bytes |
| --- | --- |
| `bmi160.c` | `df3ff5e019db827287be52619d30ee647bcabee65f9a0bd3ddacef2ea908b591` |
| `bmi160.h` | `c28edf703c23f4c25ee4a8a08ff06e4b705c106638ee62e2e9116bf01639628c` |
| `bmi160_defs.h` | `abcb11556b25f374f4f8da05ee5f7f80d758df93abc32129ecb63131dcf78960` |
| `LICENSE` | `b2f8040032341e9aed1224d0c72a3fbf57c24977b1462aafb4091dc2e691527e` |
