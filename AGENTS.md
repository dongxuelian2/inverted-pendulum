# Repository instructions

## Language

All repository content must be written in English: source-code comments, identifiers, documentation, mathematical exposition, user interfaces, tests, figures and labels, commit messages, pull requests, and issue descriptions.

## Organization

- Keep one canonical directory in `studies/<descriptive-kebab-case-name>/` per distinct pendulum system or research problem.
- Maintain the root README as a compact OEIS-style index: study link, problem, actual result, and artifact links. Keep the root free of setup instructions and redundant status labels; add a computed preview where it adds value.
- Keep each study independently runnable and testable. Its README defines assumptions, coordinates, units, equations, algorithms, reproduction commands, and verified results.
- Keep model code, controller/solver code, tests, and visualization logically separated. Place automated tests in `tests/` and preview-generation utilities in `tools/`. Keep browser entry points and preview SVGs easy to locate. Small studies may use a single compact model module if the boundaries remain clear.
- Extract shared code only when at least two studies demonstrably benefit; avoid speculative frameworks, placeholder studies, and duplicate canonical artifacts.
- Preserve existing paths unless a migration is necessary and all references are updated.

## Research and engineering

- Mathematics first: derive the governing model and explicitly state the physical and numerical assumptions. Implement the actual equations, not scripted decorative motion.
- Use suitable control and optimization algorithms; compare alternatives when the problem requires it. Prefer CPU-friendly, reproducible methods unless training is justified.
- Test the model, constraints, numerical convergence and controller performance with relevant reproducible cases. Separate mathematical guarantees from finite numerical observations.
- Generate animations and figures from computed trajectories. Provide a browser-viewable HTML or SVG artifact where meaningful.
- Support Linux; prefer portable commands and minimal dependencies. Record required versions and seeds. Never commit caches, secrets, or unnecessary generated intermediates.
- Resolve discovered implementation defects in the current task. Report completed results and material limitations concisely; do not add unsolicited research roadmaps or staged progress reports.
