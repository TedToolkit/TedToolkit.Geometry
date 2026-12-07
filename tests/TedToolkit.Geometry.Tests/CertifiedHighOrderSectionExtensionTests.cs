using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepConverterTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedHighOrderSectionExtensionTests
{
    [Test]
    [Arguments("g2-fixed", 2, false, SurfaceBoundarySides.MaximumV, .16)]
    [Arguments("g3-equal-area", 3, true, SurfaceBoundarySides.MinimumV, .1)]
    [Arguments("g4-fixed", 4, false, SurfaceBoundarySides.MaximumV, .12)]
    public async Task Should_continue_the_high_order_section_like_the_pinned_definition(
        string fixture, int order, bool equalArea, SurfaceBoundarySides side, double distance)
    {
        var native = (await SolidCoreReference.ReadObservations("blend_section_extension",
            "TEDTOOLKIT_BLEND_SECTION_EXTENSION_REFERENCE"))[fixture];
        await Assert.That(native[0]).IsEqualTo(1);
        var definition = CreatePlanarDefinition(order, equalArea ? null : .3);
        await Assert.That(definition.TryCreateSplineForm(native[1], out var certified)).IsTrue();
        var source = certified!;
        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, distance, side);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.SourceDomain).IsEqualTo(source.Domain);
        await Assert.That(result.MaximumSourceError).IsEqualTo(0);
        var continued = (ProceduralBlendSurface3d)result.Surface!;
        await Assert.That(ReferenceEquals(continued.Definition, definition)).IsTrue();
        await Assert.That(continued.FormDeviationBound).IsGreaterThan(source.FormDeviationBound);
        await Assert.That(continued.FormDeviationBound / native[2]).IsEqualTo(1d).Within(.025);

        var start = side == SurfaceBoundarySides.MinimumV ? 0d : 1d;
        var end = side == SurfaceBoundarySides.MinimumV ? result.Domain.V.Min : result.Domain.V.Max;
        await Assert.That(end).IsEqualTo(native[6]).Within(1e-8);
        await Assert.That(result.Length!.Value.Lower).IsEqualTo(native[4]).Within(1e-8);
        await Assert.That(result.Length.Value.Upper).IsEqualTo(native[5]).Within(1e-8);

        var json = JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(continued));
        var restored = (ProceduralBlendSurface3d)SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        await Assert.That(restored.HasSectionContinuation).IsTrue();
        await Assert.That(restored.FormDeviationBound).IsEqualTo(continued.FormDeviationBound);
        await Assert.That(() => restored.Definition.Evaluate(.5, end)).Throws<ArgumentOutOfRangeException>();
        var i = 7;
        foreach (var fraction in new[] { 0d, .35, .7, 1d })
        {
            var v = double.Lerp(start, end, fraction);
            var jet = restored.EvaluateWithDerivatives(.5, v);
            var net = restored.NurbsForm.Evaluate(.5, v);
            await Assert.That(net.OffsetFrom(new(native[i], native[i + 1], native[i + 2])).Length).IsLessThan(2e-8);
            await Assert.That(jet.Point.OffsetFrom(new(native[i + 3], native[i + 4], native[i + 5])).Length).IsLessThan(2e-8);
            await Assert.That(jet.DerivativeU.Subtract(new(native[i + 6], native[i + 7], native[i + 8])).Length).IsLessThan(2e-7);
            await Assert.That(jet.DerivativeV.Subtract(new(native[i + 9], native[i + 10], native[i + 11])).Length).IsLessThan(2e-7);
            await Assert.That(jet.Point.OffsetFrom(net).Length).IsLessThan(continued.FormDeviationBound);
            i += 12;
        }
    }

    [Test]
    public async Task Should_grow_the_g2_bound_by_the_closed_form_and_stay_short_of_the_pole()
    {
        const double initialBound = 1e-8;
        var definition = CreatePlanarDefinition(2, .5);
        await Assert.That(definition.TryCreateSplineForm(initialBound, out var certified)).IsTrue();
        var source = certified!;
        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, .3, SurfaceBoundarySides.MaximumV,
            CertifiedSurfaceContinuation.Tangent);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var extended = (ProceduralBlendSurface3d)result.Surface!;
        var limit = extended.Domain.V.Max;
        await Assert.That(limit).IsGreaterThan(1).And.IsLessThan(2);
        var x = 2 * limit - 1;
        var (previous, current) = (1d, x);
        for (var i = 1; i < 7 + source.NurbsForm.DegreeV; i++)
            (previous, current) = (current, 2 * x * current - previous);
        var sourceWeight = source.NurbsForm.Weights.ToArray().Max();
        var continuedWeight = extended.NurbsForm.Weights.ToArray().Min();
        var railWeight = 1 - .5 * limit;
        var want = initialBound * current * sourceWeight / (continuedWeight * railWeight * railWeight);
        await Assert.That(extended.FormDeviationBound).IsGreaterThanOrEqualTo(want);
        await Assert.That(extended.FormDeviationBound).IsLessThanOrEqualTo(want * (1 + 1e-9) + result.MaximumConstructionError);
        for (var i = 0; i <= 8; i++)
        for (var j = 0; j <= 8; j++)
        {
            var u = i / 8d;
            var v = double.Lerp(1, limit, j / 8d);
            var gap = extended.Evaluate(u, v).OffsetFrom(extended.NurbsForm.Evaluate(u, v)).Length;
            await Assert.That(gap).IsLessThanOrEqualTo(extended.FormDeviationBound);
        }
        for (var i = 0; i < source.NurbsForm.ControlPoints.Length; i++)
        {
            var u = i / source.NurbsForm.ControlPointCountV;
            var v = i % source.NurbsForm.ControlPointCountV;
            var j = u * extended.NurbsForm.ControlPointCountV + v;
            await Assert.That(extended.NurbsForm.ControlPoints[j]).IsEqualTo(source.NurbsForm.ControlPoints[i]);
            await Assert.That(extended.NurbsForm.Weights[j]).IsEqualTo(source.NurbsForm.Weights[i]);
        }

        var longExtension = source.ExtendBoundaryByCertifiedDistance(source.Domain, 50, SurfaceBoundarySides.MaximumV,
            CertifiedSurfaceContinuation.Tangent);
        if (longExtension.Status == CertifiedSurfaceExtensionStatus.Extended)
            await Assert.That(longExtension.Domain.V.Max).IsLessThan(2);
        else
            await Assert.That(longExtension.Status is CertifiedSurfaceExtensionStatus.DistanceNotCertified or
                CertifiedSurfaceExtensionStatus.NonpositiveWeight).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_section_weight_pole_even_when_the_net_continues()
    {
        var native = (await SolidCoreReference.ReadObservations("blend_section_extension",
            "TEDTOOLKIT_BLEND_SECTION_EXTENSION_REFERENCE"))["g2-weight-pole"];
        await Assert.That(native[0]).IsEqualTo(2);
        var definition = CreatePlanarDefinition(2, .99);
        var form = new BSplineSurface(1, 1,
            [new(0, 0, 2), new(0, 2, 0), new(10, 0, 2), new(10, 2, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var source = new ProceduralBlendSurface3d(definition, form, 3);
        var spline = form.ExtendBoundaryByCertifiedDistance(.2, SurfaceBoundarySides.MaximumV);
        await Assert.That(spline.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);

        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, .2, SurfaceBoundarySides.MaximumV);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.NonpositiveWeight);
        await Assert.That(result.Surface).IsNull();
        var multi = source.ExtendBoundariesByCertifiedDistance(source.Domain, .2, SurfaceBoundarySides.MaximumV);
        await Assert.That(multi.Failure!.Value.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.NonpositiveWeight);
        await Assert.That(ReferenceEquals(multi.Surface, source)).IsTrue();
    }

    [Test]
    public async Task Should_enclose_a_varying_equal_area_weight_and_differentiate_the_continued_section()
    {
        var native = (await SolidCoreReference.ReadObservations("blend_section_extension",
            "TEDTOOLKIT_BLEND_SECTION_EXTENSION_REFERENCE"))["g2-varying-equal-area"];
        var definition = CertifiedBlendFaceTests.CreateHighOrderSplineSupportRound("polynomial", 2, null);
        await Assert.That(definition.TryCreateSplineForm(new(.47, .53), 2e-5, out var certified)).IsTrue();
        var source = certified!;
        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, .012, SurfaceBoundarySides.MaximumV);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var continued = (ProceduralBlendSurface3d)result.Surface!;
        var v = double.Lerp(1, native[6], .35);
        await Assert.That(v).IsGreaterThan(1).And.IsLessThan(continued.Domain.V.Max);
        var nativeJet = continued.EvaluateWithDerivatives(.5, v);
        const int sample = 7 + 12;
        await Assert.That(nativeJet.Point.OffsetFrom(new(native[sample + 3], native[sample + 4], native[sample + 5])).Length)
            .IsLessThan(2e-8);
        await Assert.That(nativeJet.DerivativeU.Subtract(new(native[sample + 6], native[sample + 7], native[sample + 8])).Length)
            .IsLessThan(2e-7);
        await Assert.That(nativeJet.DerivativeV.Subtract(new(native[sample + 9], native[sample + 10], native[sample + 11])).Length)
            .IsLessThan(2e-7);
        const double h = 1e-6;
        foreach (var u in new[] { .48, .5, .52 })
        {
            var jet = continued.EvaluateWithDerivatives(u, v);
            var along = continued.Evaluate(u + h, v).OffsetFrom(continued.Evaluate(u - h, v)).Divide(2 * h);
            var across = continued.Evaluate(u, v + h).OffsetFrom(continued.Evaluate(u, v - h)).Divide(2 * h);
            await Assert.That(jet.Point.OffsetFrom(continued.Evaluate(u, v)).Length).IsLessThan(1e-8);
            await Assert.That(jet.Point.OffsetFrom(continued.NurbsForm.Evaluate(u, v)).Length).IsLessThan(continued.FormDeviationBound);
            await Assert.That(jet.DerivativeU.Subtract(along).Length).IsLessThan(2e-6);
            await Assert.That(jet.DerivativeV.Subtract(across).Length).IsLessThan(2e-6);
        }
    }

    internal static HighOrderRoundSurface3d CreatePlanarDefinition(int order, double? weight)
    {
        var first = new PlanarSurface3d(default, new(20, 0, 0), new(0, 0, 10));
        var second = new PlanarSurface3d(default, new(20, 0, 0), new(0, 10, 0));
        var leader = new LineSegment3d(new(0, 2, 2), new(10, 2, 2));
        var seed = new BSplineCurve2d(1, [new(0, .2), new(.5, .2)], [0, 0, 1, 1]);
        return ExactRoundBuilder.CreateHighOrderRoundSurface(new(first, -2), new(second, 2), leader, seed, seed, order, weight);
    }
}
