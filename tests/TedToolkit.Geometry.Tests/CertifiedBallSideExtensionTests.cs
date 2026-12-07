namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedBallSideExtensionTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("all-small", .1)]
    [Arguments("all-caps", 100d)]
    [Arguments("far-small", 1e-3)]
    [Arguments("tiny", 1e-12)]
    [Arguments("swapped-caps", 100d)]
    [Arguments("short-shoulder-cap", 100d)]
    public async Task Should_continue_the_ball_patch_on_its_sphere_and_keep_the_original_net(string name, double distance)
    {
        var native = (await SolidCoreReference.ReadObservations("ball_side_extensions",
            "TEDTOOLKIT_BALL_SIDE_EXTENSIONS_REFERENCE"))[name];
        var center = name == "far-small" ? new Point3d(1e5, 1e5, 0) : new Point3d(1, -2, .5);
        var swapped = name == "swapped-caps";
        var source = CreatePatch(center, swapped, name == "short-shoulder-cap");
        var selected = name switch
        {
            "far-small" or "short-shoulder-cap" => SurfaceBoundarySides.MinimumU,
            "tiny" => SurfaceBoundarySides.MaximumU,
            _ => SurfaceBoundarySides.All,
        };
        var result = source.ExtendBoundariesByCertifiedDistance(Unit, distance, selected, CertifiedSurfaceContinuation.Ruled);
        await Assert.That(result.Failure).IsNull();
        var patch = (BallPatchSurface3d)result.Surface;
        await Assert.That(patch.Label).IsEqualTo(source.Label);
        await Assert.That(result.MaximumSourceError).IsEqualTo(0);
        await Assert.That(result.SourceDomain).IsEqualTo(Unit);

        for (var i = 0; i < result.Sides.Count; i++)
        {
            var offset = 2 + 3 * i;
            var row = result.Sides[i];
            await Assert.That((int)row.Status).IsEqualTo((int)native[offset]);
            if (row.Length is not { } length)
                continue;
            var measured = double.Lerp(length.Lower, length.Upper, .5);
            var expected = double.Lerp(native[offset + 1], native[offset + 2], .5);
            var slack = Math.Max(5e-12 * expected, length.Rounding + native[offset + 2] - native[offset + 1]);
            await Assert.That(measured).IsEqualTo(expected).Within(slack);
            await Assert.That(length.Converged).IsTrue();
            await Assert.That(length.Truncation).IsEqualTo(0);
            await Assert.That(length.Rounding).IsLessThanOrEqualTo(measured * 1e-6);
        }

        if (name == "tiny")
            await Assert.That(ReferenceEquals(patch, source)).IsTrue();
        var domain = result.Domain;
        await Assert.That(domain.Min.X).IsEqualTo(native[14]).Within(2e-8);
        await Assert.That(domain.Min.Y).IsEqualTo(native[15]).Within(2e-8);
        await Assert.That(domain.Max.X).IsEqualTo(native[16]).Within(2e-8);
        await Assert.That(domain.Max.Y).IsEqualTo(native[17]).Within(2e-8);
        for (var i = 0; i < result.Sides.Count; i++)
        {
            var uv = SideMiddle(domain, result.Sides[i].Side);
            var actual = patch.Evaluate(uv.X, uv.Y).OffsetFrom(center);
            var offset = 18 + i * 3;
            await Assert.That(actual.Subtract(new(native[offset], native[offset + 1], native[offset + 2])).Length)
                .IsLessThan(6e-9);
        }

        var seed = source.Spline;
        var grown = patch.Spline;
        var uShift = domain.Min.X < Unit.Min.X ? seed.DegreeU : 0;
        var vShift = domain.Min.Y < Unit.Min.Y ? seed.DegreeV : 0;
        for (var u = 0; u < seed.ControlPointCountU; u++)
        for (var v = 0; v < seed.ControlPointCountV; v++)
        {
            var from = u * seed.ControlPointCountV + v;
            var to = (u + uShift) * grown.ControlPointCountV + v + vShift;
            await Assert.That(grown.ControlPoints[to]).IsEqualTo(seed.ControlPoints[from]);
            await Assert.That(grown.Weights[to]).IsEqualTo(seed.Weights[from]);
        }
        foreach (var u in new[] { .11, .42, .89 })
        foreach (var v in new[] { .09, .54, .93 })
        {
            var point = patch.Evaluate(domain.U.Evaluate(u), domain.V.Evaluate(v));
            await Assert.That(point.OffsetFrom(center).Length).IsEqualTo(2).Within(7e-11);
        }
    }

    private static BallPatchSurface3d CreatePatch(Point3d center, bool swapped, bool shortShoulder)
    {
        var (sine, cosine) = shortShoulder ? Math.SinCos(1.1) : (1d, 0d);
        if (!BSplineSurface.TryCreateSphericalTriangle(center, 2, new(1, 0, 0),
                new(cosine, sine, 0), new(cosine, 0, sine), out var net) ||
            !BallPatchSurface3d.TryCreate(swapped ? net.SwapUV() : net, new(center, 2), out var patch))
            throw new InvalidOperationException("The octant fixture could not be constructed.");
        return patch;
    }

    private static Point2d SideMiddle(Bounds2d bounds, SurfaceBoundarySides side) => side switch
    {
        SurfaceBoundarySides.MinimumU => new(bounds.Min.X, bounds.Midpoint.Y),
        SurfaceBoundarySides.MaximumU => new(bounds.Max.X, bounds.Midpoint.Y),
        SurfaceBoundarySides.MinimumV => new(bounds.Midpoint.X, bounds.Min.Y),
        _ => new(bounds.Midpoint.X, bounds.Max.Y),
    };
}
