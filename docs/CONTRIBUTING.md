# Contributing to rclnodejs

Thank you for considering contributing to rclnodejs. All help appreciated.

## Bugs and Feature Requests

If you've noticed a bug or have a feature request, [make one](https://github.com/RobotWebTools/rclnodejs/issues/new)! It's generally best if you get confirmation of your bug or approval for your feature request this way before starting to code.

## Getting Started

### Communications and Coordination

If there is a bug or feature request you would like to work on begin by communicating your interest in resolving it. A project maintainer will assign the issue to you.

### AI-Assisted Contributions

AI tools may assist with code, tests, and documentation. You remain responsible for understanding, reviewing, testing, and ensuring copyright and license compliance for your changes. Disclose AI use in the PR; AI-assistance commit trailers are not required. Write issue and PR descriptions and discussion replies yourself. Language assistance is allowed; automated participation is not. Unverified contributions may be rejected without review. See the [OSRF policy](<https://github.com/openrobotics/osra-policies-and-procedures/blob/main/OSRF%20Policy%20on%20the%20Use%20of%20Generative%20Tools%20(%E2%80%9CGenerative%20AI%E2%80%9D)%20in%20Contributions.md>) and [ROS guidelines](https://discourse.openrobotics.org/t/guidelines-for-ai-assisted-contributions-in-the-ros-project/55903).

Use the [rclnodejs contributor skill](../.github/skills/rclnodejs-contributor/SKILL.md) alongside this guide for coding conventions, verification, reviews, and commit logs. The usual tests, CI checks, and maintainer review still apply.

In VS Code with Copilot Agent Skills support, open the cloned repository folder, start a new Agent chat, and invoke the skill with your task:

```text
/rclnodejs-contributor review my changes
```

Skills load on demand; automatic selection is not guaranteed. For assistants without skill discovery, ask them to read the linked skill file and follow it for the task.

### Process

Here's the process to follow once a bug or feature request has been assigned to you:

#### Setting up your rclnodejs codebase

1. Fork the rclnodejs project. Refer to the [Building from Scratch Guide](BUILDING.md).
2. Build your the base project and ensure the test suite runs.
3. Make a branch for your new code.

#### Coding your Fix or Feature

1. Code your fix or new feature on your new branch.
2. Code new tests or modify existing tests to cover your changes.
3. Check for coding style compliance: `npm run lint`. Fix any coding style issues.
4. Run the test suite and ensure all tests pass.
5. Commit your changes to your cloned repo.

#### Submitting your Code

1. Submit your changes for review by opening a Pull Request (PR) on the rclnodejs project. Fix any CI failures resulting from your code changes.
2. The PR will be reviewed by the project team members. Please keep the PR updated to reflect reviewer comments and requests. You may also be requested to rebase the PR and fix any conflicts. When the PR has gained "Looks Good To Me (LGTM)" status, the project maintainers will merge the PR.
