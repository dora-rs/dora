This crate corresponds to the Node API for Dora.

## Building

To build the Python module for development:

```bash
uv venv --seed -p 3.11
uv pip install -e .
```

## Type hinting

Editors and type checkers read the stub file `dora/__init__.pyi`. It is written by hand, so update it whenever you change the module's Python API.
