using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetContinuityReportTests
{
    private static readonly SeamContinuityTolerances BoxLimits = new(1e-9, .1, 1e-7, 1e-7, 1e-7);

    /// <summary>Verifies record-order traversal and the deduplication of an explicit seam selection.</summary>
    [Test]
    public async Task Should_match_native_edge_selection()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var native = await ReadReference();
        var all = BrepOperations.GetContinuityReport(record, 3, BoxLimits);
        await Assert.That(all.Seams.Length).IsEqualTo((int)native["seam-report-box-all"][0]);
        await Assert.That(all.Unmeasured.Length).IsEqualTo((int)native["seam-report-box-all"][1]);
        await Assert.That(all.Seams.ToArray().Select(seam => seam.Edge.Index).SequenceEqual(Enumerable.Range(0, record.Edges.Length))).IsTrue();

        var picked = BrepOperations.GetContinuityReport(record, 5, BoxLimits, [new(2), new(0), new(2)]).Seams.ToArray();
        var indices = native["seam-report-box-selection"];
        await Assert.That(picked.Length).IsEqualTo((int)indices[0]);
        await Assert.That(picked.Select(seam => (double)seam.Edge.Index).SequenceEqual(indices[1..])).IsTrue();
    }

    /// <summary>Verifies that a station grade and a whole-edge certificate preserve their independent native states.</summary>
    [Test]
    [Arguments("crease", .1)]
    [Arguments("loose", 2d)]
    [Arguments("not-decided", Math.PI)]
    public async Task Should_match_box_continuity_and_tangency(string name, double angleLimit)
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var report = BrepOperations.GetContinuityReport(record, 5, BoxLimits with { NormalAngleRadians = angleLimit }, [new(0)]);
        var seam = report.Seams.ToArray().Single();
        var native = (await ReadReference())[$"seam-report-box-{name}"];
        await CheckMetadata(seam, native);
        var stations = seam.Stations.ToArray();
        for (var i = 0; i < stations.Length; i++)
        {
            await Assert.That(stations[i].Fraction).IsEqualTo(native[8 + 7 * i]).Within(1e-14);
            await CheckValues(stations[i].Measure, native, 8 + 7 * i);
        }
        await Assert.That(seam.WorstStations).IsEqualTo(new SeamWorstStations(0, 0, 0, 0, 0));
    }

    /// <summary>Verifies consecutive G1 through G4 thresholds and the location of each nonzero maximum on a stitched sheet.</summary>
    [Test]
    public async Task Should_match_varying_cross_seam_curvature_and_the_worst_stations()
    {
        var record = BrepConverter.ToRecord(SeamReportReference.StitchedGraph());
        var native = await ReadReference();
        var full = new SeamContinuityTolerances(1e-9, .01, 3, 3, 30);
        foreach (var (name, limits) in new[]
        {
            ("g1", full with { CurvatureJump = 1 }),
            ("g2", full with { CurvatureChangeJump = 1 }),
            ("g3", full with { CurvatureChangeRateJump = 2 }),
            ("g4", full),
        })
        {
            var seam = BrepOperations.GetContinuityReport(record, 5, limits).Seams.ToArray().Single();
            var expected = native[$"seam-report-graph-{name}"];
            await CheckMetadata(seam, expected);
            var stations = seam.Stations.ToArray();
            var ordered = stations.OrderBy(station => station.Measure.Point.Y).ToArray();
            for (var i = 0; i < ordered.Length; i++)
            {
                await Assert.That(ordered[i].Measure.Point.Y).IsEqualTo(expected[9 + 7 * i]).Within(1e-12);
                await CheckValues(ordered[i].Measure, expected, 8 + 7 * i);
            }
            foreach (var (reportedIndex, nativeIndex) in new[]
            {
                (seam.WorstStations.CurvatureJump, (int)expected[5]),
                (seam.WorstStations.CurvatureChangeJump, (int)expected[6]),
                (seam.WorstStations.CurvatureChangeRateJump, (int)expected[7]),
            })
                await Assert.That(stations[reportedIndex].Measure.Point.Y).IsEqualTo(expected[9 + 7 * nativeIndex]).Within(1e-12);
        }
    }

    /// <summary>Verifies the native validation of station limits, tolerances, and explicitly selected seam IDs.</summary>
    [Test]
    public async Task Should_reject_invalid_reports()
    {
        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4));
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4);
        var cylinderRecord = BrepConverter.ToRecord(cylinder);
        var periodic = SeamReportReference.PeriodicSelfSeam(cylinder);
        var expected = (await ReadReference())["seam-report-invalid"];
        await Assert.That(expected.Take(6).All(flag => flag == 1)).IsTrue();
        Action tooFew = () => BrepOperations.GetContinuityReport(box, 2, BoxLimits);
        Action tooMany = () => BrepOperations.GetContinuityReport(box, 258, BoxLimits);
        Action unknownEdge = () => BrepOperations.GetContinuityReport(box, 3, BoxLimits, [new(box.Edges.Length)]);
        Action negative = () => BrepOperations.GetContinuityReport(box, 3, BoxLimits with { Gap = -1 });
        Action nonfinite = () => BrepOperations.GetContinuityReport(box, 3, BoxLimits with { CurvatureJump = double.NaN });
        Action selfSeam = () => BrepOperations.GetContinuityReport(cylinderRecord, 3, BoxLimits, [periodic]);
        await Assert.That(tooFew).Throws<ArgumentOutOfRangeException>();
        await Assert.That(tooMany).Throws<ArgumentOutOfRangeException>();
        await Assert.That(unknownEdge).Throws<ArgumentOutOfRangeException>();
        await Assert.That(negative).Throws<ArgumentOutOfRangeException>();
        await Assert.That(nonfinite).Throws<ArgumentOutOfRangeException>();
        await Assert.That(selfSeam).Throws<ArgumentException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("seam_reports_current", "TEDTOOLKIT_SEAM_REPORTS_REFERENCE");

    private static async Task CheckMetadata(SeamContinuityReport seam, double[] native)
    {
        await Assert.That(seam.Stations.Length).IsEqualTo((int)native[2]);
        await Assert.That(seam.OrderAtStations).IsEqualTo(native[0] < 0 ? null : (SeamContinuityOrder?)native[0]);
        var certificate = seam.WholeEdgeTangency is { } result ? (int)result.Tangency + 1 : 0;
        await Assert.That(certificate).IsEqualTo((int)native[1]);
    }

    private static async Task CheckValues(SeamContinuityMeasure measure, double[] native, int offset)
    {
        await Assert.That(measure.Gap).IsEqualTo(native[offset + 2]).Within(2e-9);
        await Assert.That(measure.NormalAngleRadians).IsEqualTo(native[offset + 3]).Within(5e-8);
        await Assert.That(measure.CurvatureJump).IsEqualTo(native[offset + 4]).Within(2e-9);
        await Assert.That(measure.CurvatureChangeJump).IsEqualTo(native[offset + 5]).Within(2e-9);
        await Assert.That(measure.CurvatureChangeRateJump).IsEqualTo(native[offset + 6]).Within(2e-8);
    }
}
