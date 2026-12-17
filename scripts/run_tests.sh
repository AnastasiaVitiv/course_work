#!/usr/bin/env bash
source "$(dirname "$0")/common.sh"
setup_env
mkdir -p build
python3 -m pytest --cov --cov-config=.coveragerc --cov-report=term-missing "$@"
