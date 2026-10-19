# Corobot C++ robot contract

C++17 hardware interface for robot lifecycle, typed observations/actions, safe target
clipping and per-instance JSON calibration. Concrete hardware adapters inherit `corobot::Robot`.

See [the adapter guide](docs/robot-contract.md), [build verification and scenario coverage](docs/verification.md),
and the [OpenSpec change](openspec/changes/define-cpp-robot-contract/proposal.md).

## Build

Requires a C++17 compiler, CMake 3.20+, and an installed nlohmann/json 3.12+ CMake package.
Dependencies are not downloaded during configuration. With a compiler and build tool on PATH:

```sh
cmake -S . -B build -DCMAKE_PREFIX_PATH=/path/to/json/install -DCMAKE_BUILD_TYPE=Debug
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
```

Use `-DBUILD_TESTING=OFF` to build just the static library. Consumers link
`corobot::corobot`; public headers use standard-library types and do not expose JSON.
All robot headers, implementations and tests live under `src/robot/`.
The test adapter is a deterministic simulator in `src/robot/tests/`, not a physical robot driver.
