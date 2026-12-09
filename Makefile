# make check   lint + unit tests (what CI runs on every push)
# make sitl    every SITL flight, each against a fresh SITL (ARDUPILOT=~/ardupilot by default)
# make voice   score the voice grammar on the phrase set (add OLLAMA=http://localhost:11434 for the LLM)
.PHONY: check lint test sitl voice

check: lint test

lint:
	uv run ruff check ground tests sim firmware

test:
	uv run pytest -q tests --ignore=tests/sitl

sitl:
	PYTHON=".venv/bin/python" tests/sitl/run_all.sh

voice:
	uv run python -m ground.voice.evaluate $(if $(OLLAMA),--ollama $(OLLAMA) --failures,)
