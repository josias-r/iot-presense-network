# Project Agent Guidelines

## Environment & Package Management
- This Python (`>=3.11`) project is managed with **`uv`**.
- Run commands, scripts, and dev tools via `uv run ...` (e.g., `uv run mesh-sign --help`, `uv run python ...`).

## Linting, Formatting & Type Checking
Configured in `pyproject.toml`:
- **Lint & fix (including import sorting):** `uv run ruff check --fix`
- **Format:** `uv run ruff format`
- **Type check (`strict` mode):** `uv run pyright`
