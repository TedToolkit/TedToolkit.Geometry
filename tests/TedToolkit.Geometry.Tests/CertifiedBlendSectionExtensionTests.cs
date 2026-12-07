using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedBlendSectionExtensionTests
{
    private const double SourceBound = .001;
    private const double FormShift = .00025;

    [Test]
    [Arguments("round-high", SurfaceBoundarySides.MaximumV, 1d)]
    [Arguments("round-low", SurfaceBoundarySides.MinimumV, .6)]
    [Arguments("round-swapped-reversed", SurfaceBoundarySides.MinimumU, .7)]
    [Arguments("round-interior-knot", SurfaceBoundarySides.MaximumV, .35)]
    [Arguments("chamfer-high", SurfaceBoundarySides.MaximumV, 1.2)]
    [Arguments("tiny", SurfaceBoundarySides.MaximumV, 1e-12)]
    public async Task Should_extend_sections_with_a_certified_form_like_solidcore(
        string fixture, SurfaceBoundarySides side, double distance)
    {
        var native = (await SolidCoreReference.ReadObservations("blend_section_extension",
            "TEDTOOLKIT_BLEND_SECTION_EXTENSION_REFERENCE"))[fixture];
        var chamfer = fixture == "chamfer-high";
        var swapped = fixture == "round-swapped-reversed";
        var multiSpan = fixture == "round-interior-knot";
        var source = CreateBlend(chamfer, swapped, multiSpan);
        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, distance, side, CertifiedSurfaceContinuation.Ruled);
        await Assert.That(result.SourceDomain).IsEqualTo(source.Domain);
        if (native[0] == 0)
        {
            await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.BelowParameterResolution);
            await Assert.That(ReferenceEquals(result.Surface, source)).IsTrue();
            await Assert.That(result.Domain).IsEqualTo(source.Domain);
            return;
        }

        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var continued = (ProceduralBlendSurface3d)result.Surface!;
        await Assert.That(ReferenceEquals(continued.Definition, source.Definition)).IsTrue();
        await Assert.That(continued.ParameterMap).IsEqualTo(source.ParameterMap);
        await Assert.That(continued.HasSectionContinuation).IsTrue();
        await Assert.That(result.MaximumSourceError).IsEqualTo(0);
        await Assert.That(result.MaximumConstructionError).IsGreaterThanOrEqualTo(0).And.IsLessThan(1e-8);
        var length = result.Length!.Value;
        await Assert.That(length.Converged).IsTrue();
        await Assert.That(length.Lower).IsEqualTo(distance).Within(1e-9);
        await Assert.That(length.Upper).IsEqualTo(distance).Within(1e-9);
        await Assert.That(length.Lower).IsEqualTo(native[4]).Within(1e-8);
        await Assert.That(length.Upper).IsEqualTo(native[5]).Within(1e-8);

        var start = PointOnSide(source.Domain, side);
        var end = PointOnSide(result.Domain, side);
        await Assert.That(swapped ? end.X : end.Y).IsEqualTo(native[6]).Within(1e-8);
        var growthArgument = 1 + 2 * end.OffsetFrom(start).Length / (multiSpan ? .5 : 1);
        var chebyshev2 = 2 * growthArgument * growthArgument - 1;
        var growth = chamfer ? chebyshev2 : 2 * chebyshev2 * chebyshev2 - 1;
        var definitionStart = source.ParameterMap.ToDefinition(start.X, start.Y).Y;
        var definitionEnd = source.ParameterMap.ToDefinition(end.X, end.Y).Y;
        var definitionMinimum = !chamfer && Math.Min(definitionStart, definitionEnd) < 1 &&
            Math.Max(definitionStart, definitionEnd) > 0 ? .5 : 1;
        var minimumWeight = chamfer ? 1 : continued.NurbsForm.Weights.ToArray().Min();
        var expectedBound = native[1] * growth / (definitionMinimum * minimumWeight) + result.MaximumConstructionError;
        await Assert.That(continued.FormDeviationBound).IsEqualTo(expectedBound).Within(1e-10);
        if (multiSpan)
            await Assert.That(continued.FormDeviationBound).IsGreaterThan(native[2]);
        else
            await Assert.That(continued.FormDeviationBound).IsEqualTo(native[2]).Within(1e-8);

        var original = source.NurbsForm;
        var grown = continued.NurbsForm;
        var uShift = side == SurfaceBoundarySides.MinimumU ? original.DegreeU : 0;
        var vShift = side == SurfaceBoundarySides.MinimumV ? original.DegreeV : 0;
        for (var u = 0; u < original.ControlPointCountU; u++)
        for (var v = 0; v < original.ControlPointCountV; v++)
        {
            var from = u * original.ControlPointCountV + v;
            var to = (u + uShift) * grown.ControlPointCountV + v + vShift;
            await Assert.That(grown.ControlPoints[to]).IsEqualTo(original.ControlPoints[from]);
            if (!original.Weights.IsEmpty)
                await Assert.That(grown.Weights[to]).IsEqualTo(original.Weights[from]);
        }

        var definitionParameters = continued.ParameterMap.ToDefinition(end.X, end.Y);
        await Assert.That(() => continued.Definition.Evaluate(definitionParameters.X, definitionParameters.Y))
            .Throws<ArgumentOutOfRangeException>();
        var json = JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(continued));
        var restored = (ProceduralBlendSurface3d)SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(restored.HasSectionContinuation).IsTrue();
        await Assert.That(restored.FormDeviationBound).IsEqualTo(continued.FormDeviationBound);
        var offset = 7;
        foreach (var fraction in new[] { 0d, .35, .7, 1d })
        {
            var uv = start.Along(end.OffsetFrom(start), fraction);
            var net = restored.NurbsForm.Evaluate(uv.X, uv.Y);
            var jet = restored.EvaluateWithDerivatives(uv.X, uv.Y);
            var ds = new Vector3d(native[offset + 6], native[offset + 7], native[offset + 8]);
            var dt = new Vector3d(native[offset + 9], native[offset + 10], native[offset + 11]);
            await Assert.That(net.OffsetFrom(new(native[offset], native[offset + 1], native[offset + 2])).Length).IsLessThan(1e-8);
            await Assert.That(jet.Point.OffsetFrom(new(native[offset + 3], native[offset + 4], native[offset + 5])).Length)
                .IsLessThan(1e-8);
            await Assert.That(jet.DerivativeU.Subtract(swapped ? dt.Scale(-1) : ds).Length).IsLessThan(1e-7);
            await Assert.That(jet.DerivativeV.Subtract(swapped ? ds : dt).Length).IsLessThan(1e-7);
            await Assert.That(restored.Evaluate(uv.X, uv.Y)).IsEqualTo(jet.Point);
            offset += 12;
        }
        foreach (var u in new[] { .04, .25, .71, .98 })
        foreach (var v in new[] { .01, .055, .21, .49, .8, .93, .99 })
        {
            var uv = new Point2d(result.Domain.U.Evaluate(u), result.Domain.V.Evaluate(v));
            await Assert.That(continued.Evaluate(uv.X, uv.Y).OffsetFrom(grown.Evaluate(uv.X, uv.Y)).Length)
                .IsLessThanOrEqualTo(continued.FormDeviationBound);
        }
    }

    [Test]
    public async Task Should_continue_both_feet_without_replacing_the_definition()
    {
        var source = CreateBlend(chamfer: false, swapped: false, multiSpan: false);
        var result = source.ExtendBoundariesByCertifiedDistance(source.Domain, .2,
            SurfaceBoundarySides.MinimumV | SurfaceBoundarySides.MaximumV);
        await Assert.That(result.Failure).IsNull();
        await Assert.That(result.SourceDomain).IsEqualTo(source.Domain);
        await Assert.That(result.Domain.V.Min).IsLessThan(0);
        await Assert.That(result.Domain.V.Max).IsGreaterThan(1);
        var continued = (ProceduralBlendSurface3d)result.Surface;
        await Assert.That(ReferenceEquals(continued.Definition, source.Definition)).IsTrue();
        await Assert.That(continued.HasSectionContinuation).IsTrue();
        var extendedSides = result.Sides.Where(static s => s.Status == CertifiedSideExtensionStatus.Extended).ToArray();
        await Assert.That(extendedSides.Length).IsEqualTo(2);
        foreach (var side in extendedSides)
        {
            var uv = PointOnSide(result.Domain, side.Side);
            var point = continued.Evaluate(uv.X, uv.Y);
            await Assert.That(point.OffsetFrom(new(point.X, 2, 2)).Length).IsEqualTo(2).Within(1e-11);
            await Assert.That(side.Length!.Value.Lower).IsEqualTo(.2).Within(1e-9);
            await Assert.That(side.Length.Value.Upper).IsEqualTo(.2).Within(1e-9);
        }
    }

    private static ProceduralBlendSurface3d CreateBlend(bool chamfer, bool swapped, bool multiSpan)
    {
        var first = new PlanarSurface3d(default, new(20, 0, 0), new(0, 0, 10));
        var second = new PlanarSurface3d(default, new(20, 0, 0), new(0, 10, 0));
        var leader = new LineSegment3d(new(0, 2, 2), new(10, 2, 2));
        var seed = new BSplineCurve2d(1, [new(0, .2), new(.5, .2)], [0, 0, 1, 1]);
        ProceduralBlendDefinition3d definition = chamfer
            ? ExactRoundBuilder.CreateChamferSurface(first, second, leader, seed, seed, new SetbackChamfer(2, 2, Math.PI / 2),
                reverseFirstNormal: true)
            : ExactRoundBuilder.CreateCircularRoundSurface(new(first, -2), new(second, 2), leader, seed, seed);
        var x = 10 + FormShift;
        var net = chamfer
            ? new BSplineSurface(1, 1, [new(FormShift, 0, 2), new(FormShift, 2, 0), new(x, 0, 2), new(x, 2, 0)],
                [0, 0, 1, 1], [0, 0, 1, 1])
            : new BSplineSurface(1, 2,
                [new(FormShift, 0, 2), new(FormShift, 0, 0), new(FormShift, 2, 0), new(x, 0, 2), new(x, 0, 0), new(x, 2, 0)],
                [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1, 1, Math.Sqrt(.5), 1]);
        if (multiSpan)
            net = net.InsertKnotV(.5);
        return swapped
            ? new(definition, net.ReverseV().SwapUV(), SourceBound, new(new(0, 1), new(1, -1), SwapAxes: true))
            : new(definition, net, SourceBound);
    }

    private static Point2d PointOnSide(Bounds2d domain, SurfaceBoundarySides side) => side switch
    {
        SurfaceBoundarySides.MinimumU => new(domain.Min.X, domain.Midpoint.Y),
        SurfaceBoundarySides.MinimumV => new(domain.Midpoint.X, domain.Min.Y),
        _ => new(domain.Midpoint.X, domain.Max.Y),
    };
}
