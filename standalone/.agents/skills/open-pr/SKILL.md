---
name: open-pr
description: >-
  Writes the solver's changelog entries and the pull request's description from the branch's whole diff, shows both to
  the owner, and then pushes and opens the draft. Use before any push or pull request of standalone work, when asked to open,
  update or describe one, when asked for changelog entries, and when the pre-push hook refuses a push.
---

# Open a Pull Request

A pull request here bundles many changes, so its title says too little and its commits too much. The
[changelog](../../../CHANGELOG.md) sits between them: one entry per change. Work from `standalone/`.

## 1. Read what changed

```sh
git fetch origin main
git log --no-merges --reverse --format='%n== %h %s%n%b' origin/main..HEAD > LOG
git diff --stat origin/main...HEAD
```

Read every commit message in full, and the diff wherever a message doesn't say what changed for a solve. Main has to be merged in
and the checks for a push done ([standalone-checks](../standalone-checks/SKILL.md)) before step 5.

## 2. Write the changelog entries

An entry is one change that someone could describe, ask about or undo on its own. Entries are about the backward search and the
code it shares: what it finds, its moves, repair and replay, commands and defaults, reports, speed, and the checks and cases used
on it. All changes to what only the forward search does are one entry together, last in the section under **Forward search only**.
When no solve, command, report or check changes, the pull request gets no entries; go to step 3.

- **Merge** commits that work towards one result, such as several speedups of the same part.
- **Split** a commit that holds two unrelated changes.
- **Drop** what the branch itself undid or replaced: a commit and its revert, a rule added and later removed, a first version. Look
  up each entry's rule, option or number in the code as it is now.
- **Drop commits main already has** under another hash, which a branch that was rebased or built on another one repeats. The diff
  against main doesn't have their change.
- **Leave out** refactors, tests, docs and deferred work, unless they change how we work, such as a new check or skill.
- **Compare with main**, not with an earlier commit of the branch. A number that measures a fix to something the branch added says
  nothing about what changed.
- **Say what a solve does differently**, then why it matters, in one to three lines. Give a measured number when a commit or a run
  has one, and never estimate. Class and function names stay out; commands and options go in.
- **End with the commits** to read for more, nine digits each, in parentheses.

Put a new section above the newest one, with the date and a few words, and the entries under bold group names as in the sections
below it. Its number is one more than the newest issue or pull request:

```sh
gh api 'repos/arvind-murty/ParkourCalculatorMod/issues?state=all&per_page=1' --jq '.[0].number'
```

Commit the changelog by itself. When main's newer section conflicts with yours, keep both, the later one on top.

## 3. Write the description

The title is `feat|fix|perf|refactor|docs|chore(standalone): ` and what matters most, in plain words. The template under `.github/`
is the mod's; use this instead, leaving out parts with nothing in them:

1. **Summary:** one or two sentences on what is better now.
2. **Changes:** the changelog entries without their commits, shortened, then one line each for bundled work the changelog leaves out.
3. **Measured:** a table against main, with what was run and how often.
4. **Known gaps:** what is still wrong or wasn't measured.
5. **When merging:** what other branches have to adapt to.
6. **Test plan:** the checks that ran, with their counts, and the ones that didn't.

It describes the diff against main, not the way there. Write it to a file outside the repository.

## 4. Ask

Show the owner the entries, the title and the description in full, and ask for the go to push and open the draft. Change what
they want changed and ask again.

## 5. Push and open the draft

Name the fork each time, since `gh` may be set to upstream's repository:

```sh
git push -u origin BRANCH
gh pr create -R arvind-murty/ParkourCalculatorMod --draft --base main --head BRANCH --title TITLE --body-file FILE
gh pr view NUMBER -R arvind-murty/ParkourCalculatorMod --json number,title,body,baseRefName
```

Compare what the last command prints with your file. If the number isn't the one in the changelog, correct it there, commit, and
ask for the go to push that.

## An open pull request

For a later push to the same branch, do all steps again: correct the section it already has instead of adding one, bring the
title and description up to date with the whole diff, and in place of `gh pr create` set them with the command below. `gh pr edit`
fails on the fork without changing anything.

```sh
gh api -X PATCH repos/arvind-murty/ParkourCalculatorMod/pulls/NUMBER -f title=TITLE -F body=@FILE
```
