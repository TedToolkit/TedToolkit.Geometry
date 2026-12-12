---
name: port-solidcore-behavior
description: Preserve pinned SolidCraft or SolidCore algorithms and behavior when porting Geometry to C#. Use for Rust-to-C# mapping, pinned reference capture, parity regressions, and Release verification.
---

# Port SolidCore Behavior

## Primary requirement

Port SolidCraft geometry to C# by preserving the algorithms and observable behavior of the Rust revision in `solidcore-pin.json`. Preserve the native operation sequence, branching, tolerances, per-result arithmetic order and rounding, topology, ordering where contractual, and acceptance or refusal. Adapt names, types, and calling conventions where C# requires them, and verify that the adaptation preserves the native contract. Treat a reproduced discrepancy in algorithm or behavior as an open parity gap until the C# port matches the pin.

Read Geometry's `AGENTS.md` and `docs/porting/README.md`. Use `docs/porting/solidcore.md` to find the owning C# module, native mapping, and existing evidence. For a parity audit, report the scope proved and each remaining difference.

## Map the behavior

1. Choose a caller-visible behavior. Record the native crate, source path, symbol, public entry point, and Rust test or golden. Trace the operations and branches that implement the behavior through the native helpers. Map these to the C# module, public entry point, and applicable TUnit cases. One ledger row represents one independently verifiable behavior and can reference several helpers, overloads, or data rows.
2. Record equivalent inputs, units, kernel configuration, defaults, and relevant operand order or orientation. Define observable outcomes before comparing code. For geometry, separate topology, validity, identity or provenance, numeric measurements, and success, emptiness, or refusal. Map Rust error kinds and statuses to the actual managed result or exception. State where the comparison uses a tolerance and where it expects exact equality.
3. Check the actual comparison. Confirm that the selected managed tests call the public API and assert the promised outcomes. A helper-level probe can explain a branch. The public-entry regression supplies the evidence for the caller contract.

In the Markdown ledger, list the pinned Rust file and symbol, the owning C# file and symbol, and the fixture and TUnit case for each behavior. Include additional paths when a native file maps to several C# files or several native files implement one behavior. A direct file-level adaptation can carry one source comment near the owning type if it applies to the entire file. Add narrower source comments at the owning code when the mappings differ within a file.

## Establish the Rust reference

- Use current-pin native output or a golden from the fixed commit for current-pin acceptance. Historical snapshots explain provenance and changes between pins. When a fixture stops compiling or its schema changes, trace the fixed source, tests, and goldens before classifying the case. Record the search and the missing evidence if the mapping remains unresolved.
- Reuse a capture whose pin, toolchain, probe, inputs, configuration, and output match. Keep the SolidCraft tree read-only. During managed porting use saved captures. For authorized recapture, run the checked-in tooling against a clean pinned source and follow the repository's Cargo target lifecycle. Preserve the fixture inputs, metadata, output keys, tolerance, and typed refusal or cause. Compare the affected C# tests against the captured file before promoting it.
- Compare canonical geometry and topology with stable identifiers or an explicit correspondence. Normalize order only when the native API leaves it unspecified. Keep the numeric bounds established by the pinned test, algorithm, or caller contract. If a difference survives the comparison, record the exact inputs and both outcomes and trace the first differing predicate, arithmetic step, or topology decision.

## Write C# comments at the right layer

Geometry comments and contributor docs use English. Preserve applicable upstream notices. For a direct algorithm adaptation, place the relevant Rust path and symbol beside the owning implementation or shared fixture. Record the precise upstream mapping, measured values, and open differences for each behavior in the ledger and fixtures. For dedicated C# documentation work, `tedtoolkit-annotations` provides `write-csharp-api-comments`.

- Use public `///` XML docs for the contract callers rely on. Include meaningful units and defaults, success and empty-result semantics, relevant exceptions, and cancellation when observable. Use `<remarks>` for caller-visible details that need more explanation, such as supported inputs, ordering, or tolerance rules. Verify each statement against the live public entry point and its actual paths.
- Use a nearby `//` for a non-obvious invariant, tolerance rationale, ordering dependency, or fallback condition. Explain why the code needs it. Give ordinary control flow to clear code and assertions.
- Describe behavior in regression names. Put the source case or golden reference once beside the relevant fixture or shared setup. Use a test comment to explain a bound or representation choice that the assertion alone cannot convey.

For `Brep.Boolean`, the empty-result documentation can say `/// <returns>The resulting body, with a single exterior region when no material remains.</returns>`. A local explanation next to planar-strip endpoint validation can say `// An unresolved contact station leaves the material classification ambiguous.`

## Evaluate SIMD on a measured hotspot

Use a representative public operation in Release to locate the hotspot. Compare the scalar and SIMD implementations with the same inputs, runtime settings, and warmup. Measure the whole operation as well as the changed kernel, and include small and large batches when setup cost matters.

Vectorize independent lanes while preserving the pinned algorithm, each lane's operation order, predicate rounding, and error bounds. Verify both execution paths against the fixed Rust commit, including topology, contractual ordering, tolerance boundaries, and empty or refused results. Check scalar and SIMD outputs bit for bit where their arithmetic is specified to be identical. Keep a portable scalar path where hardware support varies. Record the CPU, runtime, workload, timing samples, and parity evidence. Retain SIMD when the equivalence checks pass and the representative workload shows a repeatable end-to-end benefit.

## Verify and record

Port the applicable Rust tests to TUnit. Preserve the input construction, operand order, options, tolerances, expected outcomes, and essential assertions. Translate setup and error reporting to the corresponding C# APIs. Include native boundary, empty-result, and refusal cases when they define the contract. Add an independent invariant or a boundary witness when the native test leaves a relevant gap. Record the Rust test or golden and the managed test beside the source mapping.

Run the smallest Release TUnit group that covers the mapped behavior and its applicable boundary and refusal cases. Check which fixture the test actually reads, including any `TEDTOOLKIT_*_REFERENCE` override. Use `verify-implementation` and the Geometry porting guide for grouped and full Release verification. Record the frozen candidate, fixture identity, exact test selection and outcome, with provenance for any tolerances.

From the Geometry root, use `./build/report-release-batch.ps1 -RunDirectory @($previousRun, $currentRun)` in PowerShell 7.2 or later with frozen runs in chronological order. Carry prior results with `-PreviousReceipt` and apply a nonempty `pending-rechecks.filter.txt` to the next targeted run. Check targeted and full-suite results separately in the receipt. Close a pending full-suite case only when it passes on a later frozen candidate with complete TUnit and manifest evidence for the same case.

When an unfiltered run fails, reproduce the same case and inputs on the frozen candidate. Compare the result and relevant code path with the fixed Rust commit. Correct managed divergences at their source, then rerun the affected Release cases and the unfiltered suite on the corrected frozen candidate. Keep the original failing receipt and the subsequent evidence together.

Record each row as verified for the stated inputs, different with reproduced outcomes, or pending with the next missing evidence. Report current-pin fixture counts, verified capability coverage, and Release outcomes separately. Complete the migration after every in-scope behavior has pinned algorithm and behavior evidence, all parity gaps in that scope are closed, and the integration candidate passes the full Release suite.

## Coordinate agents and reuse build artifacts

Follow Geometry's `AGENTS.md` for parallel work and verification. Use subagents when independent evidence checks or edits can proceed without overlapping ownership. Give each implementation agent one behavior, exact writable paths, the fixed Rust inputs, and the expected test filter. Ask a read-only reviewer to check source mapping, tolerance boundaries, and refusal evidence against the proposed changes.

Let the coordinator collect the changes, run one incremental Release build for the batch, and run the combined affected TUnit group on that frozen candidate. Reuse the shared checkout, native captures, and verified build outputs. Check disk headroom before freezing, and keep a single unfiltered suite running at a time. While the coordinator builds or tests, keep new agent drafts outside the compiled candidate and use the repository's existing scratch directories and native reference build lifecycle.

## Geometry examples

| Case | Evidence to retain |
| --- | --- |
| WR-614 | Map the through-pocket and notch empty intersections, narrow-strip valid union, and ambiguous collapse refusal as separate public-entry cases. Check material volume and sorted face areas within their measured allowances, with exact topology counts where the pinned golden specifies them. |
| WR-619 | Replay both operand orders through the public Boolean entry point. Check the forward material region, topology, and volume. For the swapped order, trace classification in primary common-edge order and check the authored merge cycle before any topology cleanup can reorder it. The fixed Rust reference reports a `Merge` refusal with status `1001`. |
| B-rep v5 | A native record version bump can be a fixture-reader change. Compare record fields and numeric observations, then prove that C# reads the newly bundled fixture and still accepts supported historical records. Record geometry parity only for cases exercised by the corresponding assertions. |
