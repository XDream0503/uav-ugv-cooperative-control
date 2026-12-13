# Third-party notices

This repository contains modified SeekFree CYT4BB7 source derived from upstream version 3.10.1, revision `1c6032d86423de10df73554ffb07eab21eec0d55`. Its C/H files retain their copyright and `GPL-3.0-or-later` notices; the complete GPL text is in `LICENSES/GPL-3.0-or-later.txt`. Project-specific changes are represented by this repository rather than by overwriting the upstream package during bootstrap.

Core0 contains STMicroelectronics VL53LMZ ULD 2.0.9 files. Their retained package notice selects BSD-3-Clause when no separate `Package_license` is present. The complete BSD text is in `LICENSES/BSD-3-Clause.txt`.

Infineon/Cypress TRAVEO T2G SDL, CMSIS binaries, Infineon crypto libraries and SeekFree device configuration binaries are not distributed in this repository. Their exact local restore set and hashes are recorded in `third_party/dependencies.lock.json`. Users must obtain them lawfully and accept applicable upstream terms. A successful local hash check is not evidence that redistribution is permitted.

The excluded SDK package also contains Arm CMSIS Core 5.6, CMSIS-DSP 1.7.0 and an unused FreeRTOS Kernel 10.4.6 copy. CMSIS is Apache-2.0 and FreeRTOS is MIT; because those files are not distributed, their license texts are referenced by SPDX identifier rather than copied into this tree. Their permissive licenses do not relicense the surrounding Infineon package or its opaque archives.

Hardware design files and manufacturing data are not distributed in this repository, so no hardware license is asserted here.
