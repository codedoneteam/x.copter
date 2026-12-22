# Repository Guidelines

## Project Structure & Module Organization

`src/xcopter/` contains the Python package. `xcopter.py` defines the asynchronous `XCopter` interface, `xarducopter.py` implements it for ArduCopter, and `mavlink.py` handles MAVLink communication. Feature-specific behavior lives in `modules/`; shared errors are in `modules/errors/`. Unit tests live in `tests/`, while `it/integration_test.py` contains a flight mission integration test. `README.MD` documents the public API and usage examples.

## Build, Test, and Development Commands

- `python -m pip install -e .` installs the package in editable mode for development; Python 3.10 or newer is required.
- `python -m pip install .` builds and installs the package using the setuptools configuration in `pyproject.toml`.
- `sh test.sh` runs unit tests with unittest discovery. Equivalently, run `python -m unittest discover -s tests -p '*_test.py'`.
- `python it/integration_test.py` runs the integration mission against the configured MAVLink endpoint. Use a properly configured simulator or controlled vehicle environment; the mission arms and commands flight.

## Coding Style & Naming Conventions

Follow the existing Python style: four-space indentation, `snake_case` for modules, functions and variables, `PascalCase` for classes, and uppercase names for constants. Preserve the asynchronous API and use `await` for copter operations. Keep changes consistent with nearby code; no formatter or linter is configured in `pyproject.toml`. Document public behavior and units in `README.MD` when they change.

## Testing Guidelines

Use the standard-library `unittest` framework. Name unit test files `*_test.py`, test classes `Test...`, and methods `test_...`; use `IsolatedAsyncioTestCase` for asynchronous cases. Mock MAVLink connections and responses as existing tests do, and cover failures and timeouts as well as successful commands. There is no configured coverage threshold. Run the unit suite before submitting changes.

## Commit & Pull Request Guidelines

The available Git history contains only `Initial commit`, so it does not establish a broader message convention. Use a concise, imperative subject describing the change. Pull requests should explain the behavior changed, list verification performed, and link any relevant issue. Highlight changes to flight behavior, configuration, or the public API.
