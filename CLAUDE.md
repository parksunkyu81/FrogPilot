# Equinox FrogPilot: Claude working rules

This repo is FrogPilot customised for the owner's Chevrolet Equinox (comma pedal, comma 3).
Work happens on branch `equinox-custom`. These rules apply on every machine.

## Task board: log every request
- The owner checks progress at https://claude.ai/artifact/1RksRRn2RXivNUob9YQcaw
  (artifact slug `0374e2cb-59d5-458e-8ab6-b72481a19fa4`, db collection `tasks`).
- Log **every** request as a document `tasks/TASK-NNN`. The number is the highest existing number + 1 (check with `db_list`).
- Fields: `requested` (YYYY-MM-DD), `category`, `title`, `status` (대기 / 진행 / 완료 / 보류), `progress` (0-100),
  `result`, `ref` (commit, file), `next` (next step; start with "사용자:" if it is the owner's), `notes`, `updated`, `checked`.
- Set `status` to 진행 when starting, raise `progress` per step, and fill `result` and `ref` when done.
- To change an existing document, read its version first (`db_get`/`db_list`) and pass `ifVersion`.
- Never write `checked`: the owner ticks it on the page.
- Write the board in Korean, like the existing tasks.
- Full rules and the page source: `.claude/skills/equinox-auto-analyze/` (SKILL.md, task-board.html).

## Machines and sync
- The owner works on two machines: the **PC at home** and the **laptop in the car**. Both keep `equinox-custom` in step through git.
- At the start of a session, run `git pull origin equinox-custom` before changing anything. If the tree has uncommitted changes, ask first.
- When work in a session is finished, ask whether to commit (which means commit and push), so the other machine can pull it.
- The task board lives online, not in git: both machines read and write the same `tasks` collection, so always check the highest TASK number with `db_list` right before creating one.
- Car-side work (SSH to the comma 3, pulling logs) normally happens on the laptop; the PC is for code and analysis at home.

## Git
- A request to commit means commit **and** push: `git push origin equinox-custom` (fast-forward only; ask before any force push).
- `origin` is `parksunkyu81/FrogPilot`. Never push to upstream `FrogAi/FrogPilot`.
- The comma 3 pulls `equinox-custom`, so anything pushed there reaches the car on the next update.

## Auto analysis
- "자동 분석해줘" (or similar) runs the project skill `equinox-auto-analyze`. Run it on demand only, never on a schedule.
- Tuning changes go to branch `equinox-tuning` and reach `equinox-custom` only after the owner approves.

## Device
- comma 3 at `172.30.1.5`, user `comma`. The SSH key path is set per machine (on the main PC it is `D:/OPENPILOT/.ssh/id_rsa`). Never commit the key.
- Do not analyse or change anything while the car is driving.
