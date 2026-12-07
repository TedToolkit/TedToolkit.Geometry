namespace TedToolkit.Geometry.Tests.OffsetSurfaceTests;

internal sealed class ExtendedLiftTests
{
    [Test]
    public async Task Should_reuse_and_continue_the_prepared_basis_like_solidcore()
    {
        var native = await ReadNative();
        var original = new OffsetSurface3d(Graph(rational: false), .2);
        await Match(original, native["clamped"]);
        var first = Prepare(original, native["legacy-first"], OffsetBasisExtensionMode.FromCurrent);
        await Match(first, native["legacy-first"]);
        var second = Prepare(first, native["legacy-second"], OffsetBasisExtensionMode.FromCurrent);
        await Match(second, native["legacy-second"]);
        await Match(first, native["legacy-first"]);
        await Match(original, native["clamped"]);
        await Assert.That(ReferenceEquals(first, Prepare(first, native["legacy-first"], OffsetBasisExtensionMode.FromCurrent))).IsTrue();
    }

    [Test]
    public async Task Should_rebuild_a_rational_extension_from_the_original_basis_independently_of_growth_order()
    {
        var native = await ReadNative();
        var original = new OffsetSurface3d(Graph(rational: true), .2);
        var first = Prepare(original, native["fixed-first"]);
        await Match(first, native["fixed-first"]);
        var second = Prepare(first, native["fixed-second"]);
        var reordered = Prepare(original, native["fixed-reordered"]);
        await Match(second, native["fixed-second"]);
        await Match(reordered, native["fixed-reordered"]);
        await Match(second, native["fixed-inside"]);
        await Match(reordered, native["fixed-inside"]);
        var source = original.EvaluateWithDerivatives(.7, .4);
        await Assert.That(second.EvaluateWithDerivatives(.7, .4)).IsEqualTo(source);
    }

    [Test]
    public async Task Should_wrap_a_periodic_axis_and_clamp_a_singular_side_before_growth()
    {
        var native = await ReadNative();
        var original = new OffsetSurface3d(Ring(), .2);
        var clamped = Prepare(original, native["periodic-clamped"], singular: SurfaceBoundarySides.MinimumV);
        await Match(clamped, native["periodic-clamped"]);
        var extended = Prepare(clamped, native["periodic-extended"]);
        await Match(extended, native["periodic-extended"]);
        await Assert.That(extended.Evaluate(1.2, -.4).OffsetFrom(clamped.Evaluate(1.2, -.4)).Length).IsLessThan(1e-12);

        var h = Math.Sqrt(.5);
        var arc = new BSplineCurve(2, [new(1.2, 0, 0), new(1.2, 1.2, 0), new(0, 1.2, 0)],
            [0, 0, 0, .25, .25, .25], [1, h, 1]);
        var uv = new Line2d(new(1, -.4), new(1, 0));
        await Assert.That(clamped.TryCertifyLift(uv, arc, new(.05, .2), 1e-7, out _)).IsTrue();
        await Assert.That(extended.TryCertifyLift(uv, arc, new(.05, .2), 1e-7, out _)).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_lifts_that_cross_the_original_chart_boundary(bool nested)
    {
        var plane = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(1, 0, .5), new(1, 1, .5)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var original = nested ? new OffsetSurface3d(new OffsetSurface3d(plane, .5), -.3) : new OffsetSurface3d(plane, .2);
        var bounds = new Bounds2d(.75, .25, 1.45, .25);
        var prepared = original.PrepareBasisExtension(bounds);
        var uv = new Line2d(bounds.Min, new(.7, 0));
        var spatial = new Line3d(original.Evaluate(.75, .25), new(.7, 0, .35));
        await Assert.That(prepared.TryCertifyLift(uv, spatial, new(0, 1), 1e-7, out var bound)).IsTrue();
        await Assert.That(bound).IsLessThanOrEqualTo(1e-7);
        await Assert.That(original.TryCertifyLift(uv, spatial, new(0, 1), 1e-7, out _)).IsFalse();
        await Assert.That(prepared.EvaluateWithDerivatives(1.3, .25).DerivativeU.X).IsEqualTo(1).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_the_original_homogeneous_basis_inside_its_chart()
    {
        var originalSpline = Graph(rational: true);
        var points = originalSpline.ControlPoints.ToArray();
        var weights = originalSpline.Weights.ToArray();
        var homogeneous = new HomogeneousBSplineSurface(2, 1, points.Select((p, i) =>
            new HomogeneousPoint3d(p.OffsetFrom(default).Scale(-weights[i]), -weights[i])).ToArray(),
            originalSpline.KnotsU, originalSpline.KnotsV);
        var offset = new OffsetSurface3d(homogeneous, .2);
        var row = (await ReadNative())["fixed-first"];
        var prepared = Prepare(offset, row);
        await Match(prepared, row);
        await Assert.That(ReferenceEquals(prepared.Basis, homogeneous)).IsTrue();
        await Assert.That(prepared.EvaluateWithDerivatives(.7, .4)).IsEqualTo(offset.EvaluateWithDerivatives(.7, .4));
    }

    private static OffsetSurface3d Prepare(OffsetSurface3d offset, double[] row,
        OffsetBasisExtensionMode mode = OffsetBasisExtensionMode.FromOriginal, SurfaceBoundarySides? singular = null) =>
        offset.PrepareBasisExtension(new Bounds2d(new Point2d(row[0], row[1])), mode, singular);

    private static async Task Match(OffsetSurface3d offset, double[] row)
    {
        var point = offset.Evaluate(row[0], row[1]);
        await Assert.That(point.X).IsEqualTo(row[2]).Within(2e-10);
        await Assert.That(point.Y).IsEqualTo(row[3]).Within(2e-10);
        await Assert.That(point.Z).IsEqualTo(row[4]).Within(2e-10);
        await Assert.That(offset.ExtendedBasis is not null).IsEqualTo(row[5] != 0);
        var spline = offset.ExtendedBasis ?? (BSplineSurface)offset.Basis;
        await Assert.That(spline.DomainU.Start).IsEqualTo(row[6]).Within(1e-12);
        await Assert.That(spline.DomainU.End).IsEqualTo(row[7]).Within(1e-12);
        await Assert.That(spline.DomainV.Start).IsEqualTo(row[8]).Within(1e-12);
        await Assert.That(spline.DomainV.End).IsEqualTo(row[9]).Within(1e-12);
    }

    private static BSplineSurface Graph(bool rational) => new(2, 1,
        [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, .15), new(1, 0, .5), new(1, 1, .8)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], rational ? [.8, .95, .9, 1.05, 1, 1.15] : []);

    private static BSplineSurface Ring()
    {
        var h = Math.Sqrt(.5);
        return new(2, 1,
            [new(1, 0, 0), new(1, 0, 1), new(1, 1, 0), new(1, 1, 1), new(0, 1, 0), new(0, 1, 1),
             new(-1, 1, 0), new(-1, 1, 1), new(-1, 0, 0), new(-1, 0, 1), new(-1, -1, 0), new(-1, -1, 1),
             new(0, -1, 0), new(0, -1, 1), new(1, -1, 0), new(1, -1, 1), new(1, 0, 0), new(1, 0, 1)],
            [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [0, 0, 1, 1],
            [1, 1, h, h, 1, 1, h, h, 1, 1, h, h, 1, 1, h, h, 1, 1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("extended_offset_lifts", "TEDTOOLKIT_EXTENDED_OFFSET_LIFTS_REFERENCE");
}
