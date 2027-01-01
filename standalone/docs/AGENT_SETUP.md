# Shared Codex, Claude Code and Antigravity setup

Use one `AGENTS.md` per scope. Every `CLAUDE.md` is a relative symlink to the
adjacent `AGENTS.md`; do not keep a second copy or an `@AGENTS.md` adapter.
The repository root and `standalone/` follow this convention. Relative links
continue to resolve in new Git worktrees.

## Global and project guidance

On this machine, the canonical personal rules are
`~/.config/agent-config/AGENTS.md`. `~/.codex/AGENTS.md`, `~/.claude/AGENTS.md`
and `~/.gemini/AGENTS.md` link there; `~/.claude/CLAUDE.md` links to
`AGENTS.md`. Global files are machine-local; install their links separately on
another machine. Do not copy personal rules into the repository.

Start standalone sessions in the assigned worktree's `standalone/` directory.
The current Codex user setting `project_root_markers = []` treats that starting
directory as the project root for instruction discovery. It is an existing
machine setting, not a repository guarantee. Starting deeper can miss the
standalone entry point; starting at the repository root loads the mod guidance.

Claude also loads ancestor instruction files. `standalone/.claude/settings.json`
excludes the repository-root `CLAUDE.md` through `claudeMdExcludes`, matching the
main checkout (`ParkourCalculatorMod*`) and worktrees under `pkc-wt/`, so a session
started in `standalone/` loads only the global rules and this guide; one started
at the repository root still loads the mod guidance. Read the root `AGENTS.md`
deliberately when a task touches the mod. See
[Claude discovery](https://code.claude.com/docs/en/memory).

`standalone/.claude/rules/` holds path-scoped rules (`search.md`, `numerics.md`, `research.md`, `tests.md`): each loads into a
Claude session when it reads, or writes, a file its `paths:` match, and points to the contracts agents must not
break there. They link docs rather than restate them; the code-to-doc table in `AGENTS.md` stays the owner, since
Codex does not read these rules. Compaction drops a loaded rule; it loads again the next time the session reads a
matching file (measured with Claude Code 2.1.311 in headless sessions).

Antigravity (`agy`) reads `AGENTS.md` directly and ignores `claudeMdExcludes` in
`standalone/.claude/settings.json`, so an `agy` session started in `standalone/`
also sees the repository-root `AGENTS.md` (capped at Antigravity's 24,000-byte
per-file rule limit); [standalone/AGENTS.md](../AGENTS.md) still governs standalone
tasks. `standalone/.agents/rules/` mirrors the path-scoped rules using
Antigravity's `trigger: model_decision` frontmatter (kept separate from
`standalone/.claude/rules/` because Claude reads `paths:` while Antigravity CLI
exposes `model_decision` rules by `description:`), and `standalone/.agents/skills/` holds
the canonical progressive-disclosure workflows (`open-pr`, `solve-and-report`,
`standalone-checks`, `trip-the-bug`), with per-skill relative symlinks from
`standalone/.claude/skills/<name>` to `../../.agents/skills/<name>` for Claude Code.
When `standalone/` is the sole sandboxed workspace in `agy`, `git` commands
cannot walk to `.git` in `..` inside the sandbox and require repo-root access or
an unsandboxed/root-terminal run.

## Branches and worktrees

- The base branch is the fork's `main`. Each workstream gets its own branch and a
  worktree under `/Users/arvindmurty/CS/pkc-wt/<workstream>`; start sessions in its
  `standalone/` directory. Do not keep worktrees under `/private/tmp`, which is wiped.
- Each worktree owns its native build trees under `build/` ([runbook](RUNBOOK.md#build)).
  The developer tools under `tools/` need only the Python standard library. Build the
  Java movement compiler adapters only for table regeneration or replay/export; their
  outputs hold absolute paths, so moving a worktree means rebuilding them.
- Retired branches are kept as pushed annotated tags `archive/<branch>`.
- The [pre-push hook](../tools/git-hooks/pre-push) refuses a push that changes the solver's sources but not the
  [changelog](../CHANGELOG.md). Turn it on once per clone, for all its worktrees, with
  `git config core.hooksPath standalone/tools/git-hooks`. A worktree whose branch doesn't have that directory yet
  pushes without it.
- Large HTTPS pushes to the fork can fail with HTTP 400; retry that push with
  `git -c http.version=HTTP/1.1 -c http.postBuffer=524288000 push ...`.

## Keep startup context small

- Keep durable scope and workflow rules in [the entry point](../AGENTS.md).
  Follow its documentation links according to the task; do not preload every
  architecture doc, plan, index or report.
- Keep current status in [current state](CURRENT_STATE.md), authority in
  [decisions](DECISIONS_AND_PLANS.md), and delayed work in
  [the deferred register](DEFERRED_WORK.md). A link is not authorization to start.
- Name the task's base commit, branch and worktree, owned scope and acceptance
  checks in the task prompt. Private session notes stay outside the repo; durable
  project contracts belong in the existing documentation.
- Use one native build per worker; do not build into another worktree's `build/`.
  Follow [the runbook](RUNBOOK.md) for setup; keep fresh outputs in its own `runs/`.

## Check a new session

Before implementation, have the agent report its physical directory, branch,
instruction sources and assigned scope. Confirm it has the global rules and
standalone guide, and check for an unexpected `AGENTS.override.md` or alternate
`CODEX_HOME` / `CLAUDE_CONFIG_DIR` when guidance is missing.
In Claude, `/context all` lists loaded memory files on supported versions.
Do not use a second model session merely to check that filesystem links resolve.
