# TedToolkit.Geometry

- This is an English-language project. Write library code in C#, and write identifiers, code comments, contributor documentation, ledger entries, and commit messages in English, even when the conversation is in another language.
- Maintain a managed geometry kernel and keep native reference tooling under `tests/Reference`.
- Use Release builds and the TUnit executable through `dotnet run` for verification.
- Group independent ports and their affected regressions in one Release run when practical. Reuse the build for that batch.
- Preserve the algorithms and observable behavior of the pinned SolidCore revision when porting to C#. Keep native operation order, predicates, tolerances, topology, and refusal conditions. Keep the SolidCraft submodule read-only and follow the [Rust reference build lifecycle](docs/porting/README.md#rust-reference-build-lifecycle).
- Link ported algorithms and fixtures to the pinned upstream paths and preserve applicable notices.
- Track conformance evidence and unresolved parity differences in [the porting plan](docs/porting/README.md).
- For new or resumed ports, use the [batch workflow and handoff template](docs/porting/README.md#batch-workflow).
- Report the overall porting evidence count as a fraction in progress replies. Obtain it with `pwsh -File build/report-solidcore-progress.ps1`.
