using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetSheetSeamsTests
{
    private const double Zone = .001;
    private static readonly SeamContinuityTolerances Limits = new(1e-8, 1e-5, 1e-7, 1e-7, 1e-7);

    /// <summary>Compares the certified ranges, selected sheet sides, station grades and all five measurements.</summary>
    [Test]
    [Arguments("partial")]
    [Arguments("raised")]
    [Arguments("ordered")]
    [Arguments("unproved")]
    public async Task Should_match_pinned_sheet_pairs(string name)
    {
        var first = Rectangle(0, -4, 0, 0, 8);
        var second = name == "unproved" ? Arch() : Rectangle(name == "raised" ? .0005 : 0, 0, 2, 4, 6);
        BrepRecord[] sheets = name == "ordered" ? [first, second, Rectangle(0, 0, 6, 4, 8)] : [first, second];
        var decisions = BrepOperations.GetSheetSeams(sheets, Zone, 5, Limits);
        var expected = (await CurvatureSampleReference.Read())[$"sheets-{name}"];
        await Assert.That(decisions.Seams.Length).IsEqualTo((int)expected[0]);
        await Assert.That(decisions.Unproved.Length).IsEqualTo((int)expected[1]);
        await Assert.That(decisions.Unmeasured.Length).IsEqualTo((int)expected[2]);
        var bodies = sheets.Select(BrepConverter.ToKernel).ToArray();
        var offset = 3;
        foreach (var seam in decisions.Seams.ToArray())
        {
            var (a, b) = seam.Boundary;
            await Assert.That(a.SheetIndex).IsEqualTo((int)expected[offset]);
            await Assert.That(b.SheetIndex).IsEqualTo((int)expected[offset + 1]);
            await Assert.That(seam.Continuity.Edge).IsEqualTo(a.Edge);
            await Assert.That(seam.Continuity.OrderAtStations).IsEqualTo(expected[offset + 6] < 0 ? null :
                (SeamContinuityOrder?)expected[offset + 6]);
            await Assert.That(seam.Continuity.WholeEdgeTangency is null).IsEqualTo(expected[offset + 7] == 1);
            var stations = seam.Continuity.Stations.ToArray();
            await Assert.That(stations.Length).IsEqualTo((int)expected[offset + 8]);
            var measurements = offset + 9;
            var nativeFirstPoint = new Point3d(expected[measurements + 1], expected[measurements + 2], expected[measurements + 3]);
            // Equivalent sheet factories may orient their recorded edge in opposite directions.
            var reversed = stations[0].Measure.Point.OffsetFrom(nativeFirstPoint).Length >
                stations[^1].Measure.Point.OffsetFrom(nativeFirstPoint).Length;
            var firstRange = new ParameterInterval(expected[offset + 2], expected[offset + 3]);
            var secondRange = new ParameterInterval(expected[offset + 4], expected[offset + 5]);
            await Assert.That(seam.FirstFractions).IsEqualTo(reversed ? Reverse(firstRange) : firstRange);
            await Assert.That(seam.SecondFractions.Length).IsEqualTo(secondRange.Length).Within(1e-12);
            await CheckBoundary(bodies[a.SheetIndex], a.Edge, seam.FirstFractions, stations);
            await CheckBoundary(bodies[b.SheetIndex], b.Edge, seam.SecondFractions, stations);
            for (var i = 0; i < stations.Length; i++)
            {
                var n = measurements + 9 * i;
                var station = stations[reversed ? stations.Length - 1 - i : i];
                var measure = station.Measure;
                await Assert.That(station.Fraction).IsEqualTo(reversed ? 1 - expected[n] : expected[n]).Within(1e-12);
                var point = new Point3d(expected[n + 1], expected[n + 2], expected[n + 3]);
                await Assert.That(measure.Point.OffsetFrom(point).Length).IsEqualTo(0).Within(1e-12);
                await Assert.That(measure.Gap).IsEqualTo(expected[n + 4]).Within(1e-10);
                await Assert.That(measure.NormalAngleRadians).IsEqualTo(expected[n + 5]).Within(5e-8);
                await Assert.That(measure.CurvatureJump).IsEqualTo(expected[n + 6]).Within(1e-9);
                await Assert.That(measure.CurvatureChangeJump).IsEqualTo(expected[n + 7]).Within(1e-9);
                await Assert.That(measure.CurvatureChangeRateJump).IsEqualTo(expected[n + 8]).Within(1e-9);
            }
            offset = measurements + 9 * stations.Length;
        }
        foreach (var pair in decisions.Unproved.ToArray())
        {
            await Assert.That(pair.First.SheetIndex).IsEqualTo((int)expected[offset++]);
            await Assert.That(pair.Second.SheetIndex).IsEqualTo((int)expected[offset++]);
            var a = bodies[pair.First.SheetIndex].GetEdge(pair.First.Edge);
            var b = bodies[pair.Second.SheetIndex].GetEdge(pair.Second.Edge);
            await Assert.That(a.Curve.Evaluate(a.Interval.Midpoint).Z).IsEqualTo(0);
            await Assert.That(b.Curve.Evaluate(b.Interval.Midpoint).Z).IsEqualTo(.5).Within(1e-12);
        }
        await Assert.That(offset).IsEqualTo(expected.Length);
    }

    /// <summary>Applies the native input checks and propagates a canceled operation.</summary>
    [Test]
    public async Task Should_validate_sheet_arguments()
    {
        var first = Rectangle(0, -4, 0, 0, 8);
        var second = Rectangle(0, 0, 2, 4, 6);
        var expected = (await CurvatureSampleReference.Read())["sheets-invalid"];
        await Assert.That(expected.All(value => value == 1)).IsTrue();
        Action one = () => BrepOperations.GetSheetSeams([first], Zone, 5, Limits);
        Action repeated = () => BrepOperations.GetSheetSeams([first, first], Zone, 5, Limits);
        Action zone = () => BrepOperations.GetSheetSeams([first, second], 0, 5, Limits);
        Action stations = () => BrepOperations.GetSheetSeams([first, second], Zone, 2, Limits);
        Action tolerance = () => BrepOperations.GetSheetSeams([first, second], Zone, 5, Limits with { Gap = double.NaN });
        Action cancelled = () => BrepOperations.GetSheetSeams([first, second], Zone, 5, Limits, new CancellationToken(true));
        await Assert.That(one).Throws<ArgumentException>();
        await Assert.That(repeated).Throws<ArgumentException>();
        await Assert.That(zone).Throws<ArgumentOutOfRangeException>();
        await Assert.That(stations).Throws<ArgumentOutOfRangeException>();
        await Assert.That(tolerance).Throws<ArgumentOutOfRangeException>();
        await Assert.That(cancelled).Throws<OperationCanceledException>();
    }

    private static async Task CheckBoundary(Brep body, BrepEdgeId id, ParameterInterval range, SeamContinuityStation[] stations)
    {
        await Assert.That(body.GetRadialEdgeUses(id).Length).IsEqualTo(1);
        var edge = body.GetEdge(id);
        var start = edge.Curve.Evaluate(edge.Interval.Evaluate(range.Min));
        var end = edge.Curve.Evaluate(edge.Interval.Evaluate(range.Max));
        var first = stations[0].Measure.Point;
        var last = stations[^1].Measure.Point;
        var sameDirection = Math.Max(first.OffsetFrom(start).Length, last.OffsetFrom(end).Length);
        var oppositeDirection = Math.Max(first.OffsetFrom(end).Length, last.OffsetFrom(start).Length);
        await Assert.That(Math.Min(sameDirection, oppositeDirection) <= Zone).IsTrue();
    }

    private static ParameterInterval Reverse(ParameterInterval range) => new(1 - range.Max, 1 - range.Min);

    private static BrepRecord Rectangle(double height, double xMin, double yMin, double xMax, double yMax) =>
        BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(0, 0, height),
            new(1, 0, 0), new(0, 1, 0)), new(xMin, yMin, xMax, yMax)));

    private static BrepRecord Arch()
    {
        var surface = new BSplineSurface(1, 2, [new(0, 2, 0), new(0, 4, 1), new(0, 6, 0),
            new(4, 2, 0), new(4, 4, 1), new(4, 6, 0)], [0, 0, 1, 1], [0, 0, 0, 1, 1, 1]);
        return BrepConverter.ToRecord(BrepPrimitives.CreateRectangularSplineSheet(surface, null));
    }
}
