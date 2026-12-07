using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceEvaluationPlanTests
{
    private static readonly FaceDomainRecord Unit = new(0, 0, 1, 1);
    private static readonly FaceDomainRecord Linear = new(-.5, -2, 5.7, 4);
    private static readonly FrameRecord Frame = new(new(3, -4, 2), new(0, 1, 0), new(0, 0, 1));
    private static readonly ImmutableArray<double> Knots = [0, 0, 1, 1];

    [Test]
    [Arguments("plane")]
    [Arguments("tensor")]
    [Arguments("closed-tensor")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("sphere")]
    [Arguments("torus")]
    [Arguments("profile-first")]
    [Arguments("angle-first")]
    [Arguments("line-profile")]
    public async Task Should_match_native_evaluator_parameters_and_first_partials(string name)
    {
        var native = await ReadNative();
        var (record, domain, samples) = Definition(name);
        var plan = SurfaceOperations.CreateEvaluationPlan(record, domain);
        var periods = plan.Evaluator switch
        {
            PlacedRevolutionSurface3d revolution when revolution.ProfileParameterFirst => new[] { revolution.ProfilePeriod ?? 0, Math.Tau },
            PlacedRevolutionSurface3d revolution => [Math.Tau, revolution.ProfilePeriod ?? 0],
            PeriodicSplineSurface3d spline => [spline.IsPeriodicU ? spline.DomainU.Length : 0, spline.IsPeriodicV ? spline.DomainV.Length : 0],
            _ => [0, 0],
        };
        await SplineSpaceTests.Match(periods, native[$"{name}-periods"], $"{name} periods");
        var mapped = new List<double>();
        var jets = new List<double>();
        var source = SurfaceConverter.ToKernel(record);
        var meshChart = TessellationSurfaceChart.Create(record, new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd));
        var nativeJets = native[$"{name}-jets"];
        foreach (var uv in samples)
        {
            var input = plan.ToEvaluatorParameters(uv);
            var tess = meshChart.MapParameters(uv);
            await SplineSpaceTests.Match([tess.X, tess.Y], [input.X, input.Y], $"{name} tessellation chart");
            mapped.AddRange([input.X, input.Y]);
            var back = plan.ToSourceParameters(input);
            await SplineSpaceTests.Match([back.X, back.Y], [uv.X, uv.Y], $"{name} unwrapped round trip");
            var tessBack = meshChart.GetAuthoredParameters(tess);
            await SplineSpaceTests.Match([tessBack.X, tessBack.Y], [uv.X, uv.Y], $"{name} unwrapped tessellation chart");
            var (point, du, dv) = plan.Evaluator.EvaluateWithDerivatives(input.X, input.Y);
            var offset = jets.Count;
            var (tessPoint, tessU, tessV) = meshChart.Evaluator.EvaluateWithDerivatives(tess.X, tess.Y);
            await SplineSpaceTests.Match([tessPoint.X, tessPoint.Y, tessPoint.Z, tessU.X, tessU.Y, tessU.Z, tessV.X, tessV.Y, tessV.Z],
                nativeJets.AsSpan(offset, 9).ToArray(), $"{name} tessellation partials");
            var nativeU = new Vector3d(nativeJets[offset + 3], nativeJets[offset + 4], nativeJets[offset + 5]);
            var nativeV = new Vector3d(nativeJets[offset + 6], nativeJets[offset + 7], nativeJets[offset + 8]);
            if (nativeU.Cross(nativeV) is { Length: > 1e-9 } nativeCross &&
                nativeCross.TryNormalizeDirection(out var nativeDirection))
            {
                var found = plan.TryEvaluateRegularNormal(input, out var normalPoint, out var unitNormal);
                await Assert.That(found).IsTrue();
                await Assert.That(normalPoint).IsEqualTo(point);
                await Assert.That(unitNormal.Subtract(nativeDirection).Length).IsLessThan(1e-8);
            }
            jets.AddRange([point.X, point.Y, point.Z, du.X, du.Y, du.Z, dv.X, dv.Y, dv.Z]);
            if (source is not (CylinderSurface3d or ConeSurface3d or SphereSurface3d or TorusSurface3d))
                continue;
            var (expected, sourceU, sourceV) = source.EvaluateWithDerivatives(uv.X, uv.Y);
            await SplineSpaceTests.Match([point.X, point.Y, point.Z], [expected.X, expected.Y, expected.Z], $"{name} spatial lift");
            var sourceNormal = sourceU.Cross(sourceV);
            if (sourceNormal.Length > 1e-9 && sourceNormal.TryNormalizeDirection(out var direction))
            {
                var normal = du.Cross(dv);
                await Assert.That(normal.TryNormalizeDirection(out var unit) && unit.Dot(direction) > 1 - 1e-12).IsTrue();
            }
        }
        await SplineSpaceTests.Match(mapped.ToArray(), native[$"{name}-mapped"], $"{name} native parameter order");
        await SplineSpaceTests.Match(jets.ToArray(), nativeJets, $"{name} native point and first partials");
    }

    [Test]
    [Arguments("plane")]
    [Arguments("tensor")]
    [Arguments("closed-tensor")]
    [Arguments("cylinder")]
    [Arguments("sphere")]
    [Arguments("torus")]
    [Arguments("angle-first")]
    public async Task Should_match_native_qualified_point_parameters_and_preserve_hinted_turns(string name)
    {
        var (record, domain, _) = Definition(name);
        var native = await ReadNative();
        var plan = SurfaceOperations.CreateEvaluationPlan(record, domain);
        (Point2d Source, Point2d? Hint) query = name switch
        {
            "plane" => (new(-2.1, 1.21), null),
            "tensor" => (new(.28, .61), null),
            "closed-tensor" => (new(.18, .62), new(3.16, .59)),
            "cylinder" => (new(.32, 1.13), new(-1.1, -2 * Math.Tau + .3)),
            "sphere" => (new(1.2, .49), new(.33, Math.Tau + 1.3)),
            "torus" => (new(1.3, .47), new(-2.1, 2 * Math.Tau + 1.25)),
            _ => (new(.35, 3.7), new(Math.Tau + .3, 3.81)),
        };
        var uv = plan.ToEvaluatorParameters(query.Source);
        var point = plan.Evaluator.Evaluate(uv.X, uv.Y);
        var found = plan.TryGetEvaluatorParameters(point, 1e-8, out var result, query.Hint);
        await Assert.That(found).IsTrue();
        var expected = native[$"{name}-projection"];
        await Assert.That(result.X).IsEqualTo(expected[0]).Within(1e-8);
        await Assert.That(result.Y).IsEqualTo(expected[1]).Within(1e-8);
        await Assert.That(plan.Evaluator.Evaluate(result.X, result.Y).OffsetFrom(point).Length).IsLessThan(1e-8);
        var meshChart = TessellationSurfaceChart.Create(record, new(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd));
        await Assert.That(meshChart.TryGetEvaluatorParameters(point, 1e-8, out var meshUv, query.Hint)).IsTrue();
        await Assert.That(meshUv.X).IsEqualTo(expected[0]).Within(1e-8);
        await Assert.That(meshUv.Y).IsEqualTo(expected[1]).Within(1e-8);
    }

    [Test]
    public async Task Should_match_native_refusals_for_an_off_chart_point_and_an_unsupported_profile()
    {
        var native = await ReadNative();
        var plane = SurfaceOperations.CreateEvaluationPlan(Definition("plane").Record, Unit);
        var cylinderRecord = Definition("cylinder").Record;
        var cylinder = SurfaceOperations.CreateEvaluationPlan(cylinderRecord, Linear);
        var placed = (PlacedRevolutionSurfaceRecord)Definition("profile-first").Record;
        CircleRecord circle = new(Frame.Origin, Frame.XAxis, Frame.YAxis, 2);
        var conic = placed with { Profile = circle };
        Action zeroHeight = () => _ = SurfaceOperations.CreateEvaluationPlan(cylinderRecord, new(0, 2, Math.Tau, 2));
        Action unsupportedProfile = () => _ = SurfaceOperations.CreateEvaluationPlan(conic, Definition("profile-first").Domain);
        await Assert.That(zeroHeight).Throws<ArgumentException>();
        await Assert.That(unsupportedProfile).Throws<NotSupportedException>();
        await SplineSpaceTests.Match([
            plane.TryGetEvaluatorParameters(new(2, -3, 4.5), 1e-6, out _) ? 0 : 1,
            cylinder.TryGetEvaluatorParameters(new(3, -4, 2), 1e-6, out _) ? 0 : 1,
            1, 1], native["refusals"], "native plan refusals");
    }

    private static (SurfaceRecord Record, FaceDomainRecord Domain, Point2d[] Samples) Definition(string name)
    {
        switch (name)
        {
            case "plane":
                return (new PlaneSurfaceRecord(new(2, -3, 4), new(2, 0, 0), new(.5, 3, 0)), Unit, [new(.18, .72), new(-2.1, 1.21)]);
            case "tensor":
                return (new HomogeneousSplineSurfaceRecord(1, 1,
                    [new(new(0, 0, 0), 1), new(new(0, 2, 1), 2), new(new(2, 0, 0), 2), new(new(1, 1, .7), 1)], Knots, Knots),
                    Unit, [new(.2, .74), new(.86, .15), new(-.1, .4)]);
            case "closed-tensor":
                return (new SplineSurfaceRecord(1, 1, [new(1, 0, 0), new(1, 0, 2), new(0, 1, 0), new(0, 1, 2),
                    new(-1, 0, 0), new(-1, 0, 2), new(0, -1, 0), new(0, -1, 2), new(1, 0, 0), new(1, 0, 2)],
                    [0, 0, .25, .5, .75, 1, 1], Knots, []), Unit, [new(.18, .62), new(2.18, .62), new(-1.33, .8)]);
            case "cylinder":
                return (new CylinderSurfaceRecord(Frame, 2.5), Linear,
                    [new(.32, -2), new(1.3, 2.1), new(Math.Tau + .58, 4), new(-2.33, 4.5)]);
            case "cone":
                return (new ConeSurfaceRecord(Frame, 2.5, -.31), Linear,
                    [new(.8, -2), new(-1.5, 1.6), new(Math.Tau - .72, 4), new(.45, -2.5)]);
            case "sphere":
                return (new SphereSurfaceRecord(Frame, 4.5), new(0, -Math.PI / 2, Math.Tau, Math.PI / 2),
                    [new(0, -Math.PI / 2), new(.7, -1.1), new(5.1, 0), new(2.3, .81), new(3, Math.PI / 2), new(1.2, Math.PI / 2 + .08)]);
            case "torus":
                return (new TorusSurfaceRecord(Frame, 5, 1.2, .37), new(0, 0, Math.Tau, Math.Tau),
                    [new(.11, 0), new(1.3, .47), new(-.8, Math.Tau + .64), new(2 * Math.Tau + .3, .6 - 3 * Math.Tau),
                        new(.9, Math.Tau - 1e-10), new(.9, Math.Tau + 1e-10)]);
            default:
                var line = name == "line-profile";
                var first = name != "angle-first";
                CurveRecord profile = line ? new SegmentRecord(new(2, 0, -2), new(3, 0, 7)) :
                    new HomogeneousSplineCurveRecord(1, [new(new(2, 0, -2), 1), new(new(6, 0, 14), 2)], [2, 2, 6, 6]);
                return (new PlacedRevolutionSurfaceRecord(profile, default, new(0, 0, 2),
                    [1.2, .2, 0, 0, 0, .9, -.1, 0, 0, 0, 1.3, 0, 8, 9, -10, 1], first),
                    line ? new(0, 0, 1, Math.Tau) : first ? new(2, 0, 6, Math.Tau) : new(0, 2, Math.Tau, 6),
                    line ? [Pair(-.2, .7), Pair(.5, 1.1), Pair(1.1, Math.Tau + .21)] :
                        [Pair(2, .7), Pair(3.4, 1.1), Pair(6, Math.Tau + .21), Pair(6.3, 2.1)]);

                Point2d Pair(double s, double a) => first ? new(s, a) : new(a, s);
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("surface_evaluation_plan", "TEDTOOLKIT_SURFACE_EVALUATION_PLAN_REFERENCE");
}
