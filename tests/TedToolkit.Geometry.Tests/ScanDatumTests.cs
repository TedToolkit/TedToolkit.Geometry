using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class ScanDatumTests
{
    private static readonly Plane3d Primary = new(new(1, 2, 3), new(0, 3, 4));
    private static readonly Vector3d Direction = new(3, 2, 1);
    private static readonly Point3d RawOrigin = new(4, -5, 7);
    private static readonly Point3d[] Samples =
    [
        new(-10, -10, .1), new(10, -10, -.1), new(10, 10, .1), new(-10, 10, -.1),
        new(0, 0, -.5), new(0, 0, .2), new(5, -5, .15), new(-5, 5, .15),
    ];

    [Test]
    public async Task Should_measure_unsigned_scan_plane_residuals_like_native()
    {
        var native = await ReadNative();
        await Assert.That(ScanDatum3d.TryFitPlane(Samples, 1e-6, out var fit)).IsTrue();
        var normal = fit.Plane.Normal;
        await SplineSpaceTests.Match([
            .. Xyz(fit.Plane.Origin), Math.Abs(normal.X), Math.Abs(normal.Y), Math.Abs(normal.Z),
            fit.SampleCount, fit.RootMeanSquareDistance, fit.MaximumDistance, Flag(fit.IsPlanar),
        ], native["noisy-plane"], "plane statistics");
        var distances = Samples.Select(sample => Math.Abs(sample.OffsetFrom(fit.Plane.Origin).Dot(normal))).ToArray();
        await Assert.That(fit.MaximumDistance).IsEqualTo(distances.Max());
        await Assert.That(fit.MaximumDistance).IsGreaterThan(.4);
        await Assert.That(Math.Abs(fit.RootMeanSquareDistance - Math.Sqrt(distances.Average(d => d * d)))).IsLessThan(1e-15);
        Point3d[] planar = [new(0, 0, 3), new(1, 0, 3), new(1, 1, 3), new(0, 1, 3)];
        await Assert.That(ScanDatum3d.TryFitPlane(planar, 1e-6, out var planarFit)).IsTrue();
        await Assert.That(planarFit.IsPlanar).IsTrue();
        await Assert.That(planarFit.MaximumDistance).IsEqualTo(0);
    }

    [Test]
    [Arguments("upright", false, false)]
    [Arguments("flip-normal", true, false)]
    [Arguments("flip-x", false, true)]
    [Arguments("flip-both", true, true)]
    public async Task Should_align_each_datum_orientation_to_the_native_tilted_target(string name, bool flipNormal, bool flipDirection)
    {
        var native = await ReadNative();
        await Assert.That(ScanDatum3d.TryUsePlane(Primary, out var fit)).IsTrue();
        await Assert.That(fit.SampleCount).IsEqualTo(0);
        await Assert.That(fit.IsPlanar).IsTrue();
        var targetOrigin = new Point3d(-8, 3, 1);
        await Assert.That(ScanDatum3d.TryBuildFrame(new(targetOrigin, new(2, 0, 1)), new(2, 5, 0), targetOrigin,
            out var target, out _)).IsTrue();
        await Assert.That(ScanAlignmentOperations.TryAlign(fit, Direction, RawOrigin, target, out var result,
            flipNormal, flipDirection)).IsTrue();
        await MatchAlignment(result, native[name], name);
        await Assert.That(Math.Abs(result.Origin.ProjectedOrigin.OffsetFrom(Primary.Origin).Dot(fit.Plane.Normal))).IsLessThan(1e-14);
        await Assert.That(result.Alignment.Transform.Transform(result.Source.Origin).OffsetFrom(target.Origin).Length).IsLessThan(1e-14);
        await Assert.That(result.Alignment.Transform.Transform(result.Source.XAxis).Subtract(target.XAxis).Length).IsLessThan(1e-14);
        await Assert.That(result.Alignment.Transform.Transform(result.Source.ZAxis).Subtract(target.ZAxis).Length).IsLessThan(1e-14);
        await Assert.That(result.Source.XAxis.Cross(result.Source.YAxis).Dot(result.Source.ZAxis)).IsGreaterThan(1 - 1e-14);
    }

    [Test]
    public async Task Should_project_a_measured_direction_and_compose_scan_placements_in_order()
    {
        var native = await ReadNative();
        await Assert.That(ScanDatum3d.TryUsePlane(Primary, out var fit)).IsTrue();
        await Assert.That(ScanAlignmentOperations.TryAlign(fit, Primary.Origin, new(4, 4, 4), RawOrigin, Frame3d.Identity,
            out var result)).IsTrue();
        await MatchAlignment(result, native["measured"], "two direction points");
        var previous = Transform3d.CreateTranslation(new(10, 5, -2));
        var combined = previous.Then(result.Alignment.Transform);
        await SplineSpaceTests.Match(Xyz(combined.Transform(new Point3d(2, 1, 5))), native["composed"], "existing placement then alignment");
    }

    [Test]
    public async Task Should_match_native_scan_datum_refusals()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match([
            Flag(!ScanDatum3d.TryFitPlane(Samples.AsSpan(0, 2), 1e-6, out _)),
            Flag(!ScanDatum3d.TryFitPlane([new(1, 0, 0), new(3, 0, 0), new(7, 0, 0)], 1e-6, out _)),
            Flag(!ScanDatum3d.TryFitPlane(Samples, 0, out _)),
            Flag(!ScanDatum3d.TryBuildFrame(Primary with { Normal = default }, Direction, RawOrigin, out _, out _)),
            Flag(!ScanDatum3d.TryBuildFrame(Primary, Primary.Normal, RawOrigin, out _, out _)),
            Flag(!ScanDatum3d.TryProjectDirection(new(1e-6, 0, 1), new(0, 0, 1), out _)),
            Flag(!ScanDatum3d.TryProjectDirection(default, new(1e-7, 0, 5), new(0, 0, 1), 1e-6, out _)),
        ], native["refusals"], "invalid datums");
    }

    private static Task MatchAlignment(ScanAlignmentResult result, double[] expected, string name)
    {
        var matrix = new double[16];
        result.Alignment.Transform.CopyColumnVectorMatrixTo(matrix);
        return SplineSpaceTests.Match([
            .. Xyz(result.Origin.ProjectedOrigin), result.Origin.Distance,
            .. Xyz(result.Source.XAxis.AsPoint()), .. Xyz(result.Source.YAxis.AsPoint()), .. Xyz(result.Source.ZAxis.AsPoint()),
            .. matrix, result.Alignment.Determinant, result.Alignment.OrthogonalityError,
        ], expected, name);
    }

    private static double[] Xyz(Point3d point) => [point.X, point.Y, point.Z];

    private static double Flag(bool value) => value ? 1 : 0;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("scan_datums", "TEDTOOLKIT_SCAN_DATUMS_REFERENCE");
}
