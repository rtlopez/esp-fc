---
name: sonarqube
description: Access SonarCloud analysis for esp-fc — quality gate, issues, measures, coverage via Web API; how the CI scan works and how to reproduce its inputs locally.
---

# SonarQube / SonarCloud access

The project is analyzed on **SonarCloud** (not a self-hosted SonarQube).

- Host: `https://sonarcloud.io`
- Project key: `rtlopez_esp-fc` (component prefix for file paths: `rtlopez_esp-fc:lib/...`)
- Organization: `rtlopez`
- Visibility: **public** — read API works without authentication.
- Dashboard: `https://sonarcloud.io/dashboard?id=rtlopez_esp-fc`

Configuration lives in `sonar-project.properties` (project key, sources, exclusions, report paths).

## Authentication

- Read-only API calls below work anonymously because the project is public.
- If `SONAR_TOKEN` is set in the environment, pass it as HTTP basic auth user (empty password):
  `curl -u "$SONAR_TOKEN:" ...`. Never commit or print the token.

## Web API quick reference

Base URL: `https://sonarcloud.io/api`. All endpoints return JSON; paginate with `p`/`ps` (page size, max 500).

```bash
# Quality gate status (pass/fail conditions)
curl -s "https://sonarcloud.io/api/qualitygates/project_status?projectKey=rtlopez_esp-fc"

# Project info / last analysis date
curl -s "https://sonarcloud.io/api/components/show?component=rtlopez_esp-fc"

# Measures — pick metric keys as needed
curl -s "https://sonarcloud.io/api/measures/component?component=rtlopez_esp-fc&metricKeys=coverage,bugs,code_smells,vulnerabilities,ncloc,duplicated_lines_density"

# Measures for a single file
curl -s "https://sonarcloud.io/api/measures/component?component=rtlopez_esp-fc:lib/Espfc/src/Connect/Cli.cpp&metricKeys=coverage,uncovered_lines"

# Open issues (filter by severity/type/file)
curl -s "https://sonarcloud.io/api/issues/search?componentKeys=rtlopez_esp-fc&resolved=false&ps=100"
curl -s "https://sonarcloud.io/api/issues/search?componentKeys=rtlopez_esp-fc&resolved=false&severities=MAJOR,CRITICAL&types=BUG"
curl -s "https://sonarcloud.io/api/issues/search?componentKeys=rtlopez_esp-fc&resolved=false&files=lib/Espfc/src/Connect/Cli.cpp"

# Security hotspots (need review status)
curl -s "https://sonarcloud.io/api/hotspots/search?projectKey=rtlopez_esp-fc&status=TO_REVIEW"

# Source lines with per-line coverage (0/1 hits per line)
curl -s "https://sonarcloud.io/api/sources/lines?key=rtlopez_esp-fc:lib/Espfc/src/Connect/Cli.cpp&from=1&to=50"

# Available metric definitions
curl -s "https://sonarcloud.io/api/metrics/search" | python3 -c "import json,sys; [print(m['key']) for m in json.load(sys.stdin)['metrics']]"
```

Useful metric keys: `coverage`, `line_coverage`, `uncovered_lines`, `new_coverage`, `bugs`, `new_bugs`,
`code_smells`, `vulnerabilities`, `security_hotspots`, `reliability_rating`, `sqale_rating`
(maintainability), `security_rating`, `duplicated_lines_density`, `ncloc`, `complexity`, `cognitive_complexity`.

For "new code" metrics prefix metric keys with `new_` (leak period baseline is shown in
`api/components/show` as `leakPeriodDate`).

## How the CI scan works

`.github/workflows/sonarqube.yml` runs on push to `master` and on PRs (skipped when `SONAR_TOKEN`
secret is absent, e.g. forks). Steps:

1. `pio run -e coverage -t compiledb` — generates `compile_commands.json` (`sonar.cfamily.compile-commands`).
2. `bin/coverage.sh` — runs `pio test -e coverage` and produces `coverage-cpp.xml` (gcovr, SonarQube format)
   and `test-report.xml` (converted JUnit via `bin/junit_to_sonar.py`).
3. `sonarqube-scan-action` uploads the analysis.

To reproduce the scanner inputs locally run the same two commands. There is no local `sonar-scanner`
upload — results appear only after a push/PR triggers the workflow.

## Scope and exclusions

- Sources: `lib`, `src`, `bin`; tests: `test`.
- Excluded from analysis: `lib/CmsisDsp/**`, `lib/betaflight/**`.
- Additionally excluded from coverage: `bin/**`.

When an issue points at an excluded path, check `sonar.exclusions` in `sonar-project.properties`
before assuming a false positive.
