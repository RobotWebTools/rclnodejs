---
name: rclnodejs-contributor
description: 'Implement, review, and verify rclnodejs contributions. Use when changing JavaScript, TypeScript declarations, native ROS bindings, tests, CI, or documentation, preparing commit messages, or checking human-written pull request descriptions.'
---

# rclnodejs Contributor Workflow

Use this workflow for AI-assisted contributions to rclnodejs. It supplements the [contribution guide](../../../docs/CONTRIBUTING.md) and [building guide](../../../docs/BUILDING.md); it does not replace repository instructions, CI, or maintainer review.

## Before Editing

1. Read applicable repository instructions and the user's requested scope. Confirm whether the task asks for implementation, review, explanation, or a proposal.
2. Check the branch, base revision, and staged/unstaged changes. Preserve unrelated work, including untracked files. Distinguish the current worktree from the pushed PR revision.
3. Start at the named file, symbol, failing test, or command. Read the owning implementation and a nearby test, then state a falsifiable hypothesis and the smallest check that can disprove it.
4. Make the smallest coherent change. Do not expand into unrelated cleanup, dependency upgrades, API changes, or already-deferred review findings without approval.

## Coding Style

- Treat [ESLint](../../../eslint.config.mjs), [Prettier](../../../.prettierrc.yml), [ignore rules](../../../.prettierignore), and [clang-format](../../../.clang-format) as the formatting authorities. Preserve the local ESM or CommonJS convention. Format named changed files; avoid the repository-wide format command for a small patch.
- Reuse existing classes, utilities, test files, and helpers. Add abstractions or files only when they remove meaningful complexity or have no suitable existing home.
- Use descriptive names and owner-specific state definitions. Names such as `DONE` must not imply successful cleanup when the state also covers incomplete cleanup.
- A leading `_` marks a class-private/internal member by convention, not JavaScript access enforcement. Do not introduce new cross-class calls or reads of these members. Use an explicit collaboration method or module helper instead; do not rename unrelated legacy private/protected members. Keep private-member style consistent within the touched file, including existing `#` members.
- Separate public APIs from internal collaboration. An unprefixed method does not automatically belong in the public TypeScript declarations; document internal helpers with the existing `@ignore` convention where appropriate. Keep actual public APIs and declarations consistent.
- Add short comments where intent, ordering, retry rules, or state transitions are not obvious. Prefer compact ASCII call stacks in inline comments over large diagrams. Preserve license and attribution headers.
- For ROS entities, follow ownership and cleanup ordering. Account for synchronous callback reentry, even on the JavaScript thread. Check liveness after potentially user-controlled evaluation and before native allocation; do not assume an entry guard remains valid after callbacks or `await`.

## Verification Procedure

1. After the first substantive edit, immediately run the cheapest relevant behavior check, scoped test, or lint/type check. Do not widen the patch before interpreting that result.
2. If the check exposes a local defect, repair that slice and rerun the same check. If it disproves the hypothesis, inspect the nearest controlling implementation before choosing a different fix.
3. Reuse existing tests and parameterize distinct code paths when useful. Avoid large test matrices that repeat the same behavior. Preserve separate failure phases, ownership boundaries, and public entry points when they exercise different logic.
4. Where practical, prove a regression fails on the unfixed revision for the expected reason and passes with the fix. Assert automatic behavior before manual cleanup can mask it. Stub native boundaries when a negative control could otherwise pass an invalid or released handle to native code.
5. Use one Sinon sandbox per test and restore it reliably. All spies used together in call-order assertions must come from the same sandbox. Compare installed dependency versions with the versions CI can resolve; an old local dependency tree can hide a fresh-install failure.
6. Verify that tests use the exact current source. Rebuild native code when it changes; a reused addon must match its source and runtime ABI. Confirm which addon is loaded so a prebuild cannot mask the change. Do not rely on a stale temporary snapshot or on a Node executable path that no longer exists.
7. Run the checks required by the touched surface and the repository. A focused local pass is not a substitute for required full-suite or platform CI gates. Stop adding reassurance checks once the relevant verification criteria are met.

### Commands and Gates

Run from the repository root after following the building guide for the installed ROS distribution and platform. Check Node, npm, and dependency versions first; supported runtime versions and development-tool requirements are not necessarily identical.

| Surface                     | Relevant checks                                                                                                                                                                                                                        |
| --------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| JavaScript behavior         | Existing scoped Mocha files, using `node --expose-gc node_modules/mocha/bin/mocha.js <test-files>`; then the required full `npm test` gate.                                                                                            |
| JavaScript/TypeScript style | Local ESLint and Prettier on changed files, respecting ignore rules; `npm run lint` for the full repository gate.                                                                                                                      |
| Public declarations         | Existing type tests via `npx --no-install tsd`; use `npm run test:package` when consumer imports, exports, declarations, or bundles are affected.                                                                                      |
| Native bindings/executor    | Build the changed native sources, run affected ROS tests, check changed C++ formatting, and use `npm run test:asan` when lifetime or concurrency changes warrant it.                                                                   |
| Package compatibility       | `npm run test:package` checks freshly built ESM/CommonJS packages and native loading paths.                                                                                                                                            |
| Documentation               | Validate Markdown, local links, examples, and technical claims; use `npm run docs` when JSDoc output is affected. Preserve one source line per prose paragraph/list item unless the existing format requires otherwise.                |
| Workflows                   | Parse GitHub Actions YAML with suitable YAML semantics, verify matrix changes and commands, and follow the actual [CI workflows](../../../.github/workflows). Report discrepancies with documentation instead of copying stale claims. |
| Any patch                   | `git diff --check`, relevant editor diagnostics when available, and a final scope review. A diff alone is not behavioral validation.                                                                                                   |

The [package scripts](../../../package.json) are authoritative for command behavior. `npm test` removes generated interfaces and includes an Electron installation/run; `npm run clean` removes build/generated output, and `npm run format` touches broad source trees. Use an isolated environment when these side effects would disturb contributor work. Preserve flags such as `--expose-gc` in test workers, but do not propagate stdin-only `--input-type` flags into workers that execute files.

## Review and Git Safety

- Review the final changes against the requested base, not only the latest commit. Use `git diff develop...HEAD` for committed PR changes and `git diff HEAD` for staged plus unstaged tracked work; include new files that belong to the task. Identify stale local base refs rather than assuming they are current.
- Lead reviews with bugs, regressions, and missing coverage, ordered by severity and anchored to file locations. Separate new regressions from pre-existing limitations, deliberately deferred work, and optional naming/style improvements. Say clearly when no issues were found.
- Distinguish code fixes, GitHub thread resolution, and CI status. An open thread can already be fixed; green CI does not prove an untested edge case. Checks on an older pushed commit do not validate newer local work.
- Do not stage, commit, amend, create branches, rebase, discard changes, or change remote review state unless requested. Never run destructive Git commands on contributor work without explicit authorization. Leave pushing and merging to the contributor; approval to commit is not approval to publish.
- Do not silently restore a patch the user reverted or reintroduce work they deferred. Report remaining risks separately and ask before changing that scope.

## Commit Logs and PR Descriptions

Follow the AI-Assisted Contributions policy in the [contribution guide](../../../docs/CONTRIBUTING.md). The contributor must write issue and PR descriptions and discussion replies personally. Do not draft or post those communications on their behalf. Translation or language clarification is allowed, but final authorship stays with the contributor. When checking a human-written PR description, verify its claims against the diff and test results rather than generating replacement prose.

For a commit log, inspect the complete final diff against the requested base first. Describe the resulting behavior, not the sequence of intermediate renames, reverted experiments, or fixes to your own draft. Do not claim a deferred or reverted fix is present.

For commit logs only, return copy-ready Markdown inside a `markdown` code fence, using this structure:

```markdown
Concise commit subject

## Summary

One short paragraph describing the final behavior and purpose.

## Changes

- Describe a concrete, verified change.
- Describe another distinct change without repeating the summary.
- Mention compatibility or regression coverage when relevant.

Fixes #<issue-number>
```

Include the issue-closing line only when the change actually resolves that issue and closure is intended. Disclose AI assistance in the human-written PR description. Commit logs do not require AI-assistance trailers; do not add them unless explicitly requested. Use accurate tool/model identifiers provided by the contributor; never invent model versions. Start every commit log with a concise commit subject, following nearby repository conventions. Do not add co-author trailers unless requested. Avoid emoji, promotional language, generic feedback requests, and unnecessary bold lead-ins. Preserve a supplied template and make only the revisions needed for accuracy.

## Final Report

- State what changed and which verification gates passed, with measured results and the Node/ROS/RMW/platform used when relevant.
- Disclose skipped or unavailable checks, unverified platforms, pending CI, and whether the current changes are committed or only local. Never reuse an older test count as a new run.
- Keep the report concise. If blocked, explain the blocker and the smallest next action. Do not call a PR ready to merge while required checks or substantive findings remain unresolved.
