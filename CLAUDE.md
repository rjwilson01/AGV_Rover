Use https://github.com/rjwilson01/AGV_Rover
All design decisions to be recorded in design.xml,

Makefile rules
All scripts to be added to makefile correctly so that nothing happens if the files are upto date
if a file gets updated by a script, the file should be autocommited in git and pushed
All should, in general,  run everything except algorithm test runs, and anything that requires user input. but look at the current exclusions from all as examples.

Issue Tracking Rules

• All issues (bugs, features, chores) live in issues/ named YYYYMMDD_HHMMSS.md (e.g., 20261228_131608.md) and follow the YAML frontmatter structure in issues/TEMPLATE.md (id, type, title, status, priority, owner, commit).
• Valid type values: bug (something is wrong), feat (something new), chore (upkeep: dependencies, scripts, data, runs, migration).
• Valid status values: open, in-progress, closed.
• Valid priority values: low, medium, high.
• Whenever you create, update, or close an issue file in issues/, immediately update the summary table in issues/README.md so the ID, title, status, priority, and relative Markdown link stay in sync.
• Keep open and in-progress issues at the top of the issues/README.md table, sorted by ID.
• issues/README.md is generated: run `python issuestore.py` after editing issue files by hand.
• A commit that resolves an issue ends its message with `Issue: <id>`. When closing, put that commit's hash in the issue's `commit` field (in a later commit, as a commit cannot hold its own hash).
