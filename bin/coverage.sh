#!/usr/bin/env bash
# Run unit tests with coverage and generate reports.
# Usage: bin/coverage.sh [--html]
#   coverage-cpp.xml, test-report.xml - SonarQube reports (C++)
#   coverage-python.xml           - SonarQube report (Python tools)
#   report/cpp-coverage/index.html    - C++ HTML report (with --html)
#   report/python-coverage/index.html - Python HTML report (with --html)

set -euo pipefail

cd "$(dirname "$0")/.."

HTML=0
[[ "${1:-}" = "--html" ]] && HTML=1

if command -v gcovr >/dev/null 2>&1; then
    GCOVR=gcovr
elif [[ -x /tmp/gv/bin/gcovr ]]; then
    GCOVR=/tmp/gv/bin/gcovr
else
    echo "Error: gcovr not found, install it with: sudo apt install gcovr (or: pipx install gcovr)" >&2
    exit 1
fi

if command -v coverage >/dev/null 2>&1; then
    COVERAGE=(coverage)
elif python3 -P -c 'import coverage' >/dev/null 2>&1; then
    COVERAGE=(python3 -P -m coverage)
else
    echo "Error: coverage not found, install it with: pipx install coverage (or: sudo apt install python3-coverage)" >&2
    exit 1
fi

BUILD_DIR=.pio/build/coverage
GCOVR_ARGS=(--root . --filter 'lib/' --exclude 'lib/CmsisDsp/' --exclude 'lib/betaflight/')
PY_COVERAGE_FILE=.pio/python.coverage

find "$BUILD_DIR" -name '*.gcda' -delete 2>/dev/null || true

pio test -e coverage --junit-output-path .pio/junit.xml
python3 bin/junit_to_sonar.py .pio/junit.xml test-report.xml coverage
"$GCOVR" "${GCOVR_ARGS[@]}" --sonarqube coverage-cpp.xml "$BUILD_DIR"
COVERAGE_FILE="$PY_COVERAGE_FILE" "${COVERAGE[@]}" run --source=tools/python -m unittest discover -s tools/python -p 'test_*.py'
COVERAGE_FILE="$PY_COVERAGE_FILE" "${COVERAGE[@]}" xml -o coverage-python.xml

if [[ "$HTML" -eq 1 ]]; then
    mkdir -p report/cpp-coverage
    "$GCOVR" "${GCOVR_ARGS[@]}" --html-details report/cpp-coverage/index.html "$BUILD_DIR"
    COVERAGE_FILE="$PY_COVERAGE_FILE" "${COVERAGE[@]}" html -d report/python-coverage
    echo "C++ HTML report: report/cpp-coverage/index.html"
    echo "Python HTML report: report/python-coverage/index.html"
fi

"$GCOVR" "${GCOVR_ARGS[@]}" --txt --print-summary "$BUILD_DIR" | tail -n 5
