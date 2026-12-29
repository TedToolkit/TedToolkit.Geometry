# Historical SolidCore test inputs

These files preserve the managed regressions against SolidCore mirror commit
`d8b62e4fedef39826d12e5956c7ebcd4402c23e6`, vendored by SolidCraft commit
`13a6beea21ffc0b256c746c4d794a2e9fa572c89` as source tree
`61967f24afbc4a30f2de219c84eb7c8329f210c1`. The tests use these historical
inputs independently of the active pin used by the Rust capture tool.

Each copy keeps the bytes of the upstream Git blob:

- `goldens/` corresponds to `crates/goldens/expected/`. The active pin no longer
  ships these output files.
- `error-scan/inputs/` contains `bare_scan.rs` and `site_scan.rs` from
  `crates/solidcore/src/error/`. The managed scanner tests verify their digests.
- `error-scan/production/` contains `mass.rs` and its selected modules from
  `crates/solidcore/src/`. The managed scanner checks their saved site counts.

The upstream [license](LICENSE), [notice](NOTICE), and [attribution](ATTRIBUTION.md)
apply to these copies. [Pinned SolidCore source](https://github.com/tangency-labs/solidcore/tree/d8b62e4fedef39826d12e5956c7ebcd4402c23e6)
