Use https://github.com/rjwilson01/AGV_Rover
All design decisions to be recorded in design.xml,

Bug Tracking Rules

• All bug reports live in bugs/ named YYYYMMDD_HHMMSS.md (e.g., 20261228_131608.md) and follow the YAML frontmatter structure in bugs/TEMPLATE.md (id, title, status, priority, owner, commit).
• Valid status values: open, in-progress, closed.
• Valid priority values: low, medium, high.
• Whenever you create, update, or close a bug file in bugs/, immediately update the summary table in bugs/README.md so the ID, title, status, priority, and relative Markdown link stay in sync.
• Keep open and in-progress bugs at the top of the bugs/README.md table, sorted by ID.
• bugs/README.md is generated: run `python bugstore.py` after editing bug files by hand.
• A commit that fixes a bug ends its message with `Bug: <id>`. When closing, put that commit's hash in the bug's `commit` field (in a later commit, as a commit cannot hold its own hash).