# TedToolkit.Geometry

- Write library code in C# and contributor documentation and code comments in English.
- Maintain a managed geometry kernel and keep native reference tooling under `tests/Reference`.
- Use Release builds and the TUnit executable through `dotnet run` for verification.
- Group independent ports and their affected regressions in one Release run when practical. Reuse the build for that batch.
- Use the pinned SolidCore source for migration scope. Keep the SolidCraft submodule read-only and follow the [Rust reference build lifecycle](docs/porting/README.md#rust-reference-build-lifecycle).
- Link ported algorithms and fixtures to the pinned upstream paths and preserve applicable notices.
- Track conformance evidence and intentional behavior differences in [the porting plan](docs/porting/README.md).
- For new or resumed ports, use the [batch workflow and handoff template](docs/porting/README.md#batch-workflow).
- Report the overall porting evidence count as a fraction in progress replies. Obtain it with `python build/report-solidcore-progress.py`.
