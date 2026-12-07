using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.ConstraintGeometry3dTests;

internal sealed class ConstructionsTests
{
    private static readonly SketchPlaneRecord SketchPlane = new(new(10, -5, 7), new(0, 0, -1), new(1, 0, 0));
    private static readonly Point2d Center = new(1.25, -.25);

    /// <summary>Matches pinned circle samples and plane-frame mappings in model space.</summary>
    [Test]
    [Arguments("plane-point")]
    [Arguments("plane-normal")]
    [Arguments("circle-frame")]
    [Arguments("arc-mapped")]
    [Arguments("arc-collapsed")]
    public async Task Should_match_the_spatial_samples(string scenario)
    {
        var native = SpatialConstraintReference.Constructions[scenario];
        var center = ConstraintOperations.PlanePoint(SketchPlane, Center);
        var actual = scenario switch
        {
            "plane-point" => Coordinates(center),
            "plane-normal" => Coordinates(ConstraintOperations.PlaneNormal(SketchPlane)),
            "circle-frame" => Coordinates(ConstraintGeometry3d.CirclePoints(center, new(0, 0, -1), new(1, 0, 0), 2, .37)),
            "arc-mapped" => Coordinates(ConstraintOperations.ArcCirclePoints(Center, new(1.75, .55), SketchPlane)),
            "arc-collapsed" => Coordinates(ConstraintOperations.ArcCirclePoints(Center, Center, SketchPlane)),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };
        await Compare(actual, native);
    }

    /// <summary>Matches coincident support in both orientations and at the native height and angular limits.</summary>
    [Test]
    [Arguments("plane-mirror", 0d, 0d)]
    [Arguments("plane-within", .5e-6, 0d)]
    [Arguments("plane-height-boundary", 1e-6, 0d)]
    [Arguments("plane-separated", 2e-6, 0d)]
    [Arguments("plane-tilt-within", 0d, 5e-10)]
    [Arguments("plane-tilt-boundary", 0d, 1e-9)]
    [Arguments("plane-tilt-outside", 0d, 2e-9)]
    public async Task Should_match_the_plane_support_decision(string scenario, double height, double tilt)
    {
        var first = SketchPlaneRecord.XY;
        var second = scenario == "plane-mirror"
            ? first with { Origin = new(4, 6, 0), YAxis = new(0, -1, 0) }
            : first with { Origin = new(0, 0, height), YAxis = new(0, 1, tilt) };
        var native = SpatialConstraintReference.Constructions[scenario][0] == 1;
        await Assert.That(ConstraintOperations.AreCoplanar(first, second)).IsEqualTo(native);
    }

    /// <summary>Matches the native orientation tolerance for both small segments and model-scale segments.</summary>
    [Test]
    [Arguments("reversed-true", 0d, -2e-9)]
    [Arguments("reversed-small", 0d, -.5e-9)]
    [Arguments("reversed-boundary", 0d, -1e-9)]
    [Arguments("reversed-long", 1e8, -.5)]
    [Arguments("reversed-long-flat", 1e8, -.05)]
    public async Task Should_match_the_plane_orientation_decision(string scenario, double x, double height)
    {
        var native = SpatialConstraintReference.Constructions[scenario][0] == 1;
        var actual = ConstraintGeometry3d.IsPlaneAngleReversed(default, new(x, 0, height), new(0, 0, 1));
        await Assert.That(actual).IsEqualTo(native);
    }

    /// <summary>Matches the rounded arc witness, equal setbacks, and each refusal reason from SolidCore.</summary>
    [Test]
    [Arguments("corner-spatial", .5)]
    [Arguments("corner-acute", .3)]
    [Arguments("corner-straight", .5)]
    [Arguments("corner-overlapping", .5)]
    [Arguments("corner-narrow", .5)]
    [Arguments("corner-short", .5)]
    [Arguments("corner-invalid-radius", 0d)]
    [Arguments("corner-nonfinite-radius", double.NaN)]
    [Arguments("corner-overflow", double.MaxValue)]
    public async Task Should_match_the_corner_arc_or_refusal(string scenario, double radius)
    {
        var native = SpatialConstraintReference.Constructions[scenario];
        var (corner, a, b) = Corner(scenario);
        var constructed = ConstraintGeometry3d.TryRoundCorner(corner, a, b, radius, out var arc, out var failure);
        await Assert.That(constructed).IsEqualTo(native[0] == 0);
        await Assert.That(failure).IsEqualTo((CornerRoundFailure)native[0]);
        if (!constructed)
        {
            await Assert.That(arc).IsEqualTo(default);
            return;
        }
        await SpatialConstraintReference.Match(arc.Setback, native[1]);
        await Compare(Coordinates((arc.Start, arc.Through, arc.End)), native[2..]);
        await SpatialConstraintReference.Match(arc.Start.OffsetFrom(corner).Length, arc.Setback);
        await SpatialConstraintReference.Match(arc.End.OffsetFrom(corner).Length, arc.Setback);
    }

    private static (Point3d Corner, Point3d First, Point3d Second) Corner(string scenario) => scenario switch
    {
        "corner-spatial" => (new(2, -1, 4), new(2, 2, 4), new(2, -1, 8)),
        "corner-acute" => (default, new(4, 0, 0), new(2, 2, 0)),
        "corner-straight" => (default, new(1, 0, 0), new(-1, 0, 0)),
        "corner-overlapping" => (default, new(1, 0, 0), new(2, 5e-7, 0)),
        "corner-narrow" => (default, new(1, 0, 0), new(1, 2e-6, 0)),
        "corner-short" => (default, new(1e-12, 0, 0), new(0, 1, 0)),
        _ => (default, new(1, 0, 0), new(0, 1, 0)),
    };

    private static double[] Coordinates(Point3d point) => [point.X, point.Y, point.Z];

    private static double[] Coordinates(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static double[] Coordinates((Point3d First, Point3d Second, Point3d Third) points) =>
        [.. Coordinates(points.First), .. Coordinates(points.Second), .. Coordinates(points.Third)];

    private static async Task Compare(double[] actual, double[] native)
    {
        await Assert.That(actual.Length).IsEqualTo(native.Length);
        for (var i = 0; i < actual.Length; i++)
            await SpatialConstraintReference.Match(actual[i], native[i]);
    }
}
