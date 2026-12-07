using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepConverterTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class CertifiedBlendSpineExtensionTests
{
    [Test]
    [Arguments("spine-new-station", 1, 3d, false, false)]
    [Arguments("spine-inside", 1, 3d, true, false)]
    [Arguments("spine-across-station", 1, 8d, true, false)]
    [Arguments("spine-reversed", 1, 8d, true, true)]
    [Arguments("spine-chamfer", 0, 2d, false, false)]
    [Arguments("spine-g3", 3, 2d, false, false)]
    public async Task Should_append_certified_spine_spans_like_solidcore(string name, int order, double distance,
        bool cut, bool reversed)
    {
        var native = (await ReadNative())[name];
        var definition = CreateDefinition(order);
        var net = CreateForm(definition);
        if (cut)
            net = net.Extract(new Bounds2d(0, 0, .5, 1));
        var map = ProceduralBlendParameterMap.Identity;
        if (reversed)
        {
            net = net.ReverseU();
            map = new(new(.5, 0), new(-1, 1));
        }
        var source = new ProceduralBlendSurface3d(definition, net, 1e-7, map);
        var side = reversed ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MaximumU;
        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, distance, side, CertifiedSurfaceContinuation.Tangent);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.SourceDomain).IsEqualTo(source.Domain);
        await Assert.That(result.MaximumSourceError).IsEqualTo(0);
        var grown = (ProceduralBlendSurface3d)result.Surface!;
        await Assert.That(grown.ParameterMap).IsEqualTo(map);
        await Assert.That(grown.FormDeviationBound).IsGreaterThanOrEqualTo(source.FormDeviationBound).And.IsLessThan(1e-6);
        var start = reversed ? source.Domain.U.Min : source.Domain.U.Max;
        var end = reversed ? result.Domain.U.Min : result.Domain.U.Max;
        await Assert.That(end).IsEqualTo(native[6]).Within(1e-8);
        await Assert.That(result.Length!.Value.Lower).IsEqualTo(native[4]).Within(1e-8);
        await Assert.That(result.Length.Value.Upper).IsEqualTo(native[5]).Within(1e-8);
        var inside = name == "spine-inside";
        await Assert.That(ReferenceEquals(grown.Definition, definition)).IsEqualTo(inside);
        await Assert.That(grown.Definition.Domain.U.Max).IsEqualTo(inside ? 1 : map.ToDefinition(end, .5).X);
        if (!inside)
        {
            var seed = (BSplineCurve2d)grown.Definition.FirstSeed;
            await Assert.That(seed.Knots.ToArray().Distinct().Count()).IsEqualTo(3);
            await Assert.That(seed.Evaluate(seed.DomainEnd).X).IsEqualTo(map.ToDefinition(end, .5).X * .5).Within(1e-10);
        }
        var n = grown.NurbsForm;
        var shift = reversed ? n.ControlPointCountU - net.ControlPointCountU : 0;
        for (var u = 0; u < net.ControlPointCountU; u++)
        for (var v = 0; v < net.ControlPointCountV; v++)
        {
            var from = u * net.ControlPointCountV + v;
            var to = (u + shift) * n.ControlPointCountV + v;
            await Assert.That(n.ControlPoints[to]).IsEqualTo(net.ControlPoints[from]);
            if (!net.Weights.IsEmpty)
                await Assert.That(n.Weights[to]).IsEqualTo(net.Weights[from]);
        }
        await Assert.That(n.KnotsU.ToArray().Count(knot => knot == start)).IsEqualTo(3);
        if (cut && !inside)
            await Assert.That(n.KnotsU.ToArray().Count(knot => knot == (reversed ? -.5 : 1))).IsEqualTo(3);

        var json = JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(grown));
        var restored = (ProceduralBlendSurface3d)SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
        var i = 7;
        foreach (var fraction in new[] { 0d, .35, .7, 1d })
        {
            var u = double.Lerp(start, end, fraction);
            var formPoint = restored.NurbsForm.Evaluate(u, .5);
            var jet = restored.EvaluateWithDerivatives(u, .5);
            await Assert.That(formPoint.OffsetFrom(new(native[i], native[i + 1], native[i + 2])).Length).IsLessThan(2e-8);
            await Assert.That(jet.Point.OffsetFrom(new(native[i + 3], native[i + 4], native[i + 5])).Length).IsLessThan(2e-8);
            var ds = new Vector3d(native[i + 6], native[i + 7], native[i + 8]);
            await Assert.That(jet.DerivativeU.Subtract(reversed ? ds.Scale(-1) : ds).Length).IsLessThan(2e-7);
            await Assert.That(jet.DerivativeV.Subtract(new(native[i + 9], native[i + 10], native[i + 11])).Length).IsLessThan(2e-7);
            i += 12;
        }
        for (var u = 0; u <= 8; u++)
        for (var v = 0; v <= 8; v++)
        {
            var parameter = double.Lerp(start, end, u / 8d);
            var section = v / 8d;
            var p = grown.Evaluate(parameter, section);
            await Assert.That(p.OffsetFrom(n.Evaluate(parameter, section)).Length).IsLessThanOrEqualTo(grown.FormDeviationBound);
        }
    }

    [Test]
    public async Task Should_follow_a_varying_equal_area_definition_from_an_interior_station()
    {
        var native = (await ReadNative())["spine-spline-support"];
        var definition = CertifiedBlendFaceTests.CreateHighOrderSplineSupportRound("polynomial", 2, null);
        await Assert.That(definition.TryCreateSplineForm(new(.48, .6), 2e-5, out var certified)).IsTrue();
        var source = certified!;
        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, .12, SurfaceBoundarySides.MaximumU);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.MaximumSourceError).IsEqualTo(0);
        var grown = (ProceduralBlendSurface3d)result.Surface!;
        await Assert.That(ReferenceEquals(grown.Definition, definition)).IsTrue();
        await Assert.That(result.Domain.U.Max).IsEqualTo(native[6]).Within(5e-6);
        await Assert.That(result.Length!.Value.Lower).IsEqualTo(native[4]).Within(1e-8);
        await Assert.That(result.Length.Value.Upper).IsEqualTo(native[5]).Within(1e-8);
        var i = 7;
        foreach (var fraction in new[] { 0d, .35, .7 })
        {
            var u = double.Lerp(source.Domain.U.Max, native[6], fraction);
            var jet = grown.EvaluateWithDerivatives(u, .5);
            await Assert.That(jet.Point.OffsetFrom(new(native[i + 3], native[i + 4], native[i + 5])).Length).IsLessThan(2e-8);
            await Assert.That(jet.DerivativeU.Subtract(new(native[i + 6], native[i + 7], native[i + 8])).Length).IsLessThan(2e-7);
            await Assert.That(jet.DerivativeV.Subtract(new(native[i + 9], native[i + 10], native[i + 11])).Length).IsLessThan(2e-7);
            await Assert.That(jet.Point.OffsetFrom(grown.NurbsForm.Evaluate(u, .5)).Length).IsLessThan(grown.FormDeviationBound);
            i += 12;
        }
    }

    [Test]
    public async Task Should_append_an_exterior_station_on_spline_supports()
    {
        var definition = CertifiedBlendFaceTests.CreateHighOrderSplineSupportRound("polynomial", 2, null);
        await Assert.That(definition.TryCreateSplineForm(new(.88, 1), 2e-5, out var certified)).IsTrue();
        var source = certified!;
        const double distance = .06;
        var result = source.ExtendBoundaryByCertifiedDistance(source.Domain, distance, SurfaceBoundarySides.MaximumU);
        await Assert.That(result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.Length!.Value.Lower).IsEqualTo(distance).Within(1e-9);
        await Assert.That(result.Length.Value.Upper).IsEqualTo(distance).Within(1e-9);
        var grown = (ProceduralBlendSurface3d)result.Surface!;
        await Assert.That(grown.Definition.Domain.U.Max).IsEqualTo(result.Domain.U.Max).And.IsGreaterThan(1);
        await Assert.That(grown.Evaluate(.93, .5).OffsetFrom(source.Evaluate(.93, .5)).Length).IsLessThan(1e-9);
        var u = double.Lerp(1, grown.Domain.U.Max, .6);
        const double v = .4;
        const double step = 1e-6;
        var jet = grown.EvaluateWithDerivatives(u, v);
        var du = grown.Evaluate(u + step, v).OffsetFrom(grown.Evaluate(u - step, v)).Divide(2 * step);
        var dv = grown.Evaluate(u, v + step).OffsetFrom(grown.Evaluate(u, v - step)).Divide(2 * step);
        await Assert.That(jet.DerivativeU.Subtract(du).Length).IsLessThan(2e-6);
        await Assert.That(jet.DerivativeV.Subtract(dv).Length).IsLessThan(2e-6);
        await Assert.That(grown.NurbsForm.Evaluate(u, v).OffsetFrom(jet.Point).Length).IsLessThan(grown.FormDeviationBound);
    }

    [Test]
    public async Task Should_refuse_a_foot_outside_a_bounded_support_and_name_a_distance_that_works()
    {
        var native = (await ReadNative())["spine-beyond-support"];
        await Assert.That(native[0]).IsEqualTo(2);
        var form = CreateForm(CreateDefinition(1));
        var source = new ProceduralBlendSurface3d(CreateDefinition(1, bounded: true), form, 1e-6);
        var refused = source.ExtendBoundaryByCertifiedDistance(source.Domain, 15, SurfaceBoundarySides.MaximumU);
        await Assert.That(refused.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.DistanceNotCertified);
        var workable = refused.WorkableDistance!.Value;
        await Assert.That(workable).IsGreaterThan(0).And.IsLessThanOrEqualTo(10 + 1e-6);
        var retried = source.ExtendBoundaryByCertifiedDistance(source.Domain, workable, SurfaceBoundarySides.MaximumU);
        await Assert.That(retried.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(retried.Length!.Value.Lower).IsEqualTo(workable).Within(2e-8);
        await Assert.That(native[2]).IsEqualTo(native[1]).Within(2e-8);
    }

    [Test]
    public async Task Should_continue_an_affine_radius_law_and_measure_spine_then_section()
    {
        var original = (CircularRoundSurface3d)CreateDefinition(1);
        var law = new BSplineCurve(1, [new(2, 0, 0), new(2.3, 0, 0)], [0, 0, 1, 1]);
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(original.First, original.Second, original.Leader,
            original.FirstSeed, original.SecondSeed, law);
        var form = CreateForm(definition);
        var source = new ProceduralBlendSurface3d(definition, form, 1e-7);
        var result = source.ExtendBoundariesByCertifiedDistance(source.Domain, .08,
            SurfaceBoundarySides.MaximumU | SurfaceBoundarySides.MaximumV);
        await Assert.That(result.Failure).IsNull();
        var grown = (ProceduralBlendSurface3d)result.Surface;
        var continued = (CircularRoundSurface3d)grown.Definition;
        await Assert.That(continued.RadiusLaw!.Evaluate(continued.Domain.U.Max).X)
            .IsEqualTo(2 + .3 * result.Domain.U.Max).Within(1e-11);
        await Assert.That(grown.HasSectionContinuation).IsTrue();
        foreach (var side in result.Sides.Where(static side => side.Length.HasValue))
            await Assert.That(side.Length!.Value.Lower).IsEqualTo(.08).Within(1e-8);
    }

    internal static ProceduralBlendDefinition3d CreateDefinition(int order, bool bounded = false)
    {
        ISurface3d first = new PlanarSurface3d(default, new(20, 0, 0), new(0, 0, 10));
        ISurface3d second = new PlanarSurface3d(default, new(20, 0, 0), new(0, 10, 0));
        if (bounded)
        {
            first = new BSplineSurface(1, 1, [default, new(0, 0, 10), new(20, 0, 0), new(20, 0, 10)], [0, 0, 1, 1], [0, 0, 1, 1]);
            second = new BSplineSurface(1, 1, [default, new(0, 10, 0), new(20, 0, 0), new(20, 10, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        }
        var leader = new LineSegment3d(new(0, 2, 2), new(10, 2, 2));
        var seed = new BSplineCurve2d(1, [new(0, .2), new(.5, .2)], [0, 0, 1, 1]);
        return order switch
        {
            0 => ExactRoundBuilder.CreateChamferSurface(first, second, leader, seed, seed, new SetbackChamfer(2, 2, Math.PI / 2),
                reverseFirstNormal: true),
            1 => ExactRoundBuilder.CreateCircularRoundSurface(new(first, -2), new(second, 2), leader, seed, seed),
            _ => ExactRoundBuilder.CreateHighOrderRoundSurface(new(first, -2), new(second, 2), leader, seed, seed, order, .3),
        };
    }

    internal static BSplineSurface CreateForm(ProceduralBlendDefinition3d definition)
    {
        ProceduralBlendSurface3d? form;
        const double bound = 1e-8;
        var made = definition switch
        {
            ChamferSurface3d chamfer => chamfer.TryCreateStraightSplineForm(bound, out form),
            CircularRoundSurface3d circle => circle.TryCreateSplineForm(bound, out form),
            _ => ((HighOrderRoundSurface3d)definition).TryCreateSplineForm(bound, out form),
        };
        return made ? form!.NurbsForm.ElevateDegreeU(3) : throw new InvalidOperationException("The spine fixture did not certify.");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("blend_section_extension", "TEDTOOLKIT_BLEND_SECTION_EXTENSION_REFERENCE");
}
