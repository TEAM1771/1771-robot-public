# Contributing

You don't need much experience to help. Try things, ask questions and don't worry about mistakes: git keeps the history, so almost anything can be undone.

New here? Set up the project with the [README](README.md), then look for issues labeled [`good first issue`](../../labels/good%20first%20issue).

## Making a change

1. Start a branch from an up-to-date `main` and name it after the change. Don't start the name with `event`, since deploying from those branches commits automatically.
2. Make the change, following the [style guide](docs/STYLE.md).
3. Run `./gradlew spotlessApply` to fix formatting and `./gradlew build` to check that it builds.
4. Test it in simulation or on the robot when you can.
5. Open a pull request into `main` and say what you tested.

## Commits

- Keep each commit to one change.
- Write the first line as an instruction: "Add", not "Added".
- Explain why in the body when it isn't obvious.
- Don't commit passwords, API keys or personal information.

## Pull requests

- Read your own diff first, and remove debug code and unrelated changes.
- Pull requests are squash-merged, so `main` gets one commit per change.
- If you used AI, say how. Only submit code you understand and have reviewed yourself.

## Reporting a problem

[Open an issue](../../issues/new/choose) and pick a template. Attach a log file if you have one.
