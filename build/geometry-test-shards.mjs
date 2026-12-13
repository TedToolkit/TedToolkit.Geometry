import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// Observed class times from Ubuntu Release run 48997731721, in seconds.
// The estimates only affect ordering and balance. Every discovered case is assigned.
const classSeconds = new Map([
  ['SetbackCornerTests', 6338],
  ['KeptCircularRimTests', 4364],
  ['CylinderRetryRoundTests', 4281],
  ['IndependentFilletChainTests', 3663],
  ['NativeTrimmedSplineOffsetTests', 2490],
  ['NativeCylinderNotchCrossSeamBlendTests', 2146],
  ['NativeWindowMitreRoundTests', 1805],
  ['RollingBallSpineTests', 1678],
  ['KeptRoundFeatureTests', 1438],
  ['ConicalBossInRoundBandTests', 1314],
  ['RoundBallPastEndTests', 1082],
  ['NativeCylinderNotchSharedRimTests', 970],
  ['TryRoundSelectedEdgesExactTangentUnionTests', 831],
  ['NativeShortArcRoundPublicTests', 799],
  ['CertifiedBlendFaceTests', 786],
  ['MixedCornerTangentSideRolloverTests', 755],
  ['NativeSplineBandSeamRelocationTests', 585],
  ['EqualHoleProtoEdgeTests', 578],
  ['TryRoundSelectedToroidalNotchTests', 561],
  ['NativeOpenShaftFlatEndRefusalTests', 554],
  ['CoincidentCylinderTrimTests', 528],
  ['RoundFeatureVolumeReferenceTests', 520],
]);

function readJson(path) {
  return JSON.parse(readFileSync(path, 'utf8'));
}

function plan(discoveryPath, outputDirectory, count) {
  const discovery = readJson(discoveryPath);
  if (discovery.schemaVersion !== 1 || !discovery.tests.length || !Number.isInteger(count) || count < 1)
    throw new Error('Invalid TUnit discovery or shard count.');

  const classes = new Map();
  const discovered = new Set();
  for (const { uid, type: { typeName } } of discovery.tests) {
    if (!uid || discovered.has(uid) || !/^[A-Za-z0-9_]+$/.test(typeName))
      throw new Error(`Invalid or duplicate discovered case: ${uid} (${typeName}).`);
    discovered.add(uid);
    if (!classes.has(typeName))
      classes.set(typeName, []);
    classes.get(typeName).push(uid);
  }

  const scheduled = Array.from(classes, ([name, cases]) => ({
    name, cases, seconds: classSeconds.get(name) ?? cases.length,
  })).sort((a, b) => b.seconds - a.seconds || a.name.localeCompare(b.name, 'en'));
  const shards = Array.from({ length: count }, (_, index) => ({
    index: index + 1, classes: [], cases: [], seconds: 0,
  }));
  for (const entry of scheduled) {
    const lowest = shards.reduce((first, next) => first.seconds <= next.seconds ? first : next);
    lowest.classes.push(entry.name);
    lowest.cases.push(...entry.cases);
    lowest.seconds += entry.seconds;
  }

  if (shards.some(shard => !shard.cases.length))
    throw new Error('The test plan contains an empty shard.');

  mkdirSync(outputDirectory, { recursive: true });
  for (const { index, classes } of shards) {
    const filter = `/*/*/(${classes.sort().join('|')})/*`;
    writeFileSync(join(outputDirectory, `shard-${index}.filter.txt`), `${filter}\n`);
  }
  writeFileSync(join(outputDirectory, 'cases.json'), JSON.stringify(shards.map(({ cases }) => cases)));
  process.stdout.write(JSON.stringify(shards.map(({ index }) => index)));
}

function verify(planDirectory, reportsDirectory) {
  const shards = readJson(join(planDirectory, 'cases.json'));
  if (!Array.isArray(shards) || !shards.length || shards.some(cases => !Array.isArray(cases) || !cases.length))
    throw new Error('The Geometry test plan is empty or invalid.');
  let total = 0;
  for (const [offset, expected] of shards.entries()) {
    const index = offset + 1;
    const folder = join(reportsDirectory, `test-results-Geometry-${index}`);
    const files = readdirSync(folder).filter(name => name.endsWith('.tunit-report.json'));
    if (files.length !== 1)
      throw new Error(`Shard ${index} needs exactly one TUnit JSON report.`);

    const report = readJson(join(folder, files[0]));
    if (report.schemaVersion !== 1 || report.assemblyName !== 'TedToolkit.Geometry.Tests' ||
      report.summary.total !== expected.length)
      throw new Error(`Shard ${index} report has an unexpected schema, assembly, or case count.`);
    const pending = new Set(expected);
    for (const test of report.groups.flatMap(group => group.tests)) {
      if (!pending.delete(test.id))
        throw new Error(`Shard ${index} repeated or unexpectedly ran ${test.id}.`);
      if (test.status !== 'passed' && test.status !== 'skipped')
        throw new Error(`Shard ${index} recorded ${test.status} for ${test.id}.`);
    }
    if (pending.size)
      throw new Error(`Shard ${index} is missing ${pending.size} planned cases.`);
    total += expected.length;
    console.log(`Geometry shard ${index}: ${report.summary.passed} passed, ${report.summary.skipped} skipped.`);
  }
  console.log(`Verified all ${total} scheduled Geometry cases across ${shards.length} shards.`);
}

const [mode, ...args] = process.argv.slice(2);
if (mode === 'plan' && args.length === 3)
  plan(args[0], args[1], Number(args[2]));
else if (mode === 'verify' && args.length === 2)
  verify(...args);
else
  throw new Error('Use plan <discovery> <output> <count> or verify <plan> <reports>.');

