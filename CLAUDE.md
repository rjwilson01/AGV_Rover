# AGV_Rover

Repository: <https://github.com/rjwilson01/AGV_Rover>

## Design decisions

All design decisions are to be recorded in `design.xml`.

## Makefile rules

- All scripts are to be added to the Makefile correctly, so that nothing happens if the files are up to date.
- If a file gets updated by a script, the file should be autocommitted in git and pushed.
- Log files are the exception: they are not committed to `main`. `make send-log` pushes the latest ones to the `logs` branch, which is replaced each time (files are gzipped).
- `all` should, in general, run everything except algorithm test runs and anything that requires user input. Look at the current exclusions from `all` as examples.

## Issue tracking rules

### Files

- All issues (bugs, features, chores) live in `issues/`, named `YYYYMMDD_HHMMSS.md` (e.g. `20261228_131608.md`).
- They follow the YAML frontmatter structure in `issues/TEMPLATE.md`: `id`, `type`, `title`, `status`, `priority`, `owner`, `commit`.

### Field values

| Field | Valid values |
|---|---|
| `type` | `bug` (something is wrong), `feat` (something new), `chore` (upkeep: dependencies, scripts, data, runs, migration) |
| `status` | `open`, `in-progress`, `closed` |
| `priority` | `low`, `medium`, `high` |

### Summary table

- Whenever you create, update, or close an issue file in `issues/`, immediately update the summary table in `issues/README.md` so the ID, title, status, priority, and relative Markdown link stay in sync.
- Keep open and in-progress issues at the top of the table, sorted by ID.
- `issues/README.md` is generated: run `python issuestore.py` after editing issue files by hand.

### Commits

- A commit that resolves an issue ends its message with `Issue: <id>`.
- When closing, put that commit's hash in the issue's `commit` field (in a later commit, as a commit cannot hold its own hash).
