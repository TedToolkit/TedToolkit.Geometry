using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PointSetTransformFitTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Point3d[] Source = [default, new(1, 0, 0), new(0, 1, 0), new(0, 0, 1), new(2, 3, 4)];
    private static readonly Point3d[] Planar = [default, new(1, 0, 0), new(0, 1, 0), new(1, 1, 0)];
    private static readonly Transform3d Stretch = new(new(1, 0, 0), new(2, .125, 0), new(0, 3, 0), new(0, 0, 4));
    private static readonly Point3d Pivot = new(4, -3, 1);

    [Test]
    [Arguments("translation")]
    [Arguments("rigid")]
    [Arguments("affine")]
    [Arguments("planar")]
    public async Task Should_match_the_native_classification_and_map_every_correspondence(string name)
    {
        var native = await ReadNative();
        var (source, target) = name switch
        {
            "translation" => (new[] { new Point3d(2, 3, 4) }, new[] { new Point3d(-1, 5, 7) }),
            "rigid" => (Source, Source.Select(Transform3d.CreateAxisRotation(Pivot, X.Add(Z), .7).Transform).ToArray()),
            "affine" => (Source, Source.Select(Stretch.Transform).ToArray()),
            _ => (Planar, Planar.Select(p => new Point3d(2 * p.X, 3, -8 * p.Y)).ToArray()),
        };
        var result = Transform3d.TryFitPointSets(source, target, out var fit);
        await Assert.That(result).IsTrue();
        await SplineSpaceTests.Match([fit.IsRigid ? 1 : 2, .. Coefficients(fit.Transform)], native[name], name);
        for (var i = 0; i < source.Length; i++)
            await Assert.That(fit.Transform.Transform(source[i]).OffsetFrom(target[i]).Length).IsLessThan(1e-12);
        var portable = TransformOperations.TryFitPointSets(source.Select(Record).ToArray(), target.Select(Record).ToArray(), out var imported);
        await Assert.That(portable && fit == imported).IsTrue();
        if (name == "planar")
        {
            var normal = fit.Transform.Transform(Z);
            await Assert.That(normal.Subtract(Y.Scale(4)).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_match_native_rank_residual_and_handedness_refusals()
    {
        var native = await ReadNative();
        var inconsistent = Source.Select(Stretch.Transform).ToArray();
        inconsistent[4] = inconsistent[4].Along(X, .01);
        var almostX = new Vector3d(100000003, 100000004, 100000006).Divide(4096);
        var almostY = new Vector3d(100000000, 100000001, 100000002).Divide(4096);
        await SplineSpaceTests.Match([
            Refuses(Source, inconsistent),
            Refuses(Source, Source.Select(p => p with { X = -p.X }).ToArray()),
            Refuses(Planar, Planar.Select(p => new Point3d(p.X, 0, 0)).ToArray()),
            Refuses(Source.AsSpan(0, 4), [default, almostX.AsPoint(), almostY.AsPoint(), almostX.Add(almostY).AsPoint()]),
            Refuses([default, new(1, 0, 0)], [default, new(0, 1, 0)]),
            Refuses([default], [new(double.NaN, 0, 0)]),
            Refuses([default], [default, new(1, 0, 0)]),
            Refuses([], []),
        ], native["fit-refusals"], "native transform refusals");

        static int Refuses(ReadOnlySpan<Point3d> source, ReadOnlySpan<Point3d> target) =>
            Transform3d.TryFitPointSets(source, target, out _) ? 0 : 1;
    }

    [Test]
    public async Task Should_match_native_frame_axes_and_rotation_then_translation()
    {
        var native = await ReadNative();
        await SplineSpaceTests.Match([
            Value(Transform3d.AreProperFrameAxes(X, Y, Z, 0)),
            Value(Transform3d.AreProperFrameAxes(X, Z, Y, 1e-9)),
            Value(Transform3d.AreProperFrameAxes(X, Y, Z, 1)),
            Value(Stretch.TryMapFrameAxes(X, X, out _)),
        ], native["frames"], "proper normal orientation");
        await Assert.That(Stretch.TryMapFrameAxes(X, Y, out var axes)).IsTrue();
        await SplineSpaceTests.Match([.. Xyz(axes.X), .. Xyz(axes.Y), .. Xyz(axes.Z)], native["mapped-axes"], "mapped frame");
        await Assert.That(Transform3d.AreProperFrameAxes(axes.X, axes.Y, axes.Z, 1e-12)).IsTrue();

        var offset = new Vector3d(-2, 3, 4);
        await Assert.That(Transform3d.TryCreateRigidMotion(offset, Pivot, new(2, -1, 4), .8, out var moved)).IsTrue();
        await SplineSpaceTests.Match(Coefficients(moved), native["rigid-motion"], "rotate then translate");
        await Assert.That(moved.Transform(Pivot).OffsetFrom(Pivot.Along(offset, 1)).Length).IsLessThan(1e-14);
        await Assert.That(Transform3d.TryCreateRigidMotion(offset, Pivot, default, 1e-13, out var nearZero)).IsTrue();
        await SplineSpaceTests.Match(Coefficients(nearZero), native["near-zero-motion"], "fallback axis");
        await SplineSpaceTests.Match([Value(!Transform3d.TryCreateRigidMotion(offset, Pivot, default, .8, out _))],
            native["motion-refusal"], "active rotation axis");
    }

    private static double[] Coefficients(Transform3d map) =>
        [map.Origin.X, map.Origin.Y, map.Origin.Z, .. Xyz(map.XAxis), .. Xyz(map.YAxis), .. Xyz(map.ZAxis)];

    private static double[] Xyz(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static Coordinate3 Record(Point3d point) => new(point.X, point.Y, point.Z);

    private static double Value(bool value) => value ? 1 : 0;

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("geometric_fitting", "TEDTOOLKIT_GEOMETRIC_FITTING_REFERENCE");
}
