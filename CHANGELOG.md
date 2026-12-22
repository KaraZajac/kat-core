# Changelog

All notable changes to kat-core are documented here. What changed before it was a library of its own is in
[KAT's changelog](https://github.com/KaraZajac/KAT/blob/main/CHANGELOG.md).

## [1.0.0] - 2026-12-22

KAT's signal core as a library, for KAT, KAT-GUI and KAT Mobile: the code of KAT 1.61.0 and the fixes after it.

### Added

- `recording`, `lines` and `spectrum`, first written for KAT-GUI: a recording as presses, frames and bits on one
  time line, and an IQ recording's spectrum.
- `radio::pipeline::RxPipeline::keep_iq`: a program that does not store a burst's raw samples need not keep them.
- `storage::set_config_dir`: the program names the folder with the user's key files. The core looks for none itself.
- The feature `testing`, for the programs' own tests.
