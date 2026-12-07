using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PointLoftThroughSectionsTests
{
    private static readonly Point3d Apex = new(5, 5, 6);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_sew_interpolated_walls_through_explicit_stations(bool rational)
    {
        var baseSection = Square(0, 10, 0, rational);
        var middle = rational ? Square(2.5, 7.5, 3, rational) : Square(0, 10, 3, rational);
        var record = BrepOperations.LoftToPointThrough([baseSection, middle], Apex, [0, .5, 1]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var volume = BrepOperations.Measure(record, 1e-8).Volume;

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(5);
        if (rational)
            await Assert.That(volume).IsEqualTo(200).Within(1e-6);
        else
        {
            await Assert.That(volume).IsGreaterThan(200);
            await Assert.That(volume).IsLessThan(600);
        }
    }

    [Test]
    public async Task Should_refuse_inconsistent_rows_and_invalid_station_parameters()
    {
        var basis = Square(0, 10, 0, false);
        var middle = Square(0, 10, 3, false);
        await Assert.That(() => BrepOperations.LoftToPointThrough([basis], Apex, [0, 1])).Throws<ArgumentOutOfRangeException>();
        ImmutableArray<CurveRecord> incomplete = [middle[0], middle[1]];
        await Assert.That(() => BrepOperations.LoftToPointThrough([basis, incomplete], Apex, [0, .5, 1])).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.LoftToPointThrough([basis, middle], new(5, 5, 0), [0, .5, 1])).Throws<ArgumentException>();

        double[][] invalid = [[0, 1], [0, .5, .9], [.1, .5, 1], [0, 0, 1], [0, double.NaN, 1]];
        foreach (var sites in invalid)
            await Assert.That(() => BrepOperations.LoftToPointThrough([basis, middle], Apex, sites)).Throws<ArgumentException>();
    }

    private static ImmutableArray<CurveRecord> Square(double min, double max, double height, bool rational)
    {
        Coordinate3[] corners = [new(min, min, height), new(max, min, height), new(max, max, height), new(min, max, height)];
        var result = ImmutableArray.CreateBuilder<CurveRecord>(corners.Length);
        for (var i = 0; i < corners.Length; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % corners.Length];
            result.Add(rational ? new SplineCurveRecord(1, [a, b], [0, 0, 1, 1], [1, 2]) : new SegmentRecord(a, b));
        }
        return result.MoveToImmutable();
    }
}
