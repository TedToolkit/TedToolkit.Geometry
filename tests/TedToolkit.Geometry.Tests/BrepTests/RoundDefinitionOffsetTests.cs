using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RoundDefinitionOffsetTests
{
    private const string Reference = "TEDTOOLKIT_ROUND_DEFINITION_OFFSETS_REFERENCE";

    [Test]
    [Arguments("concave-positive", .5)]
    [Arguments("concave-negative", -.5)]
    [Arguments("concave-collapse", 2d)]
    public async Task Should_match_the_native_tilted_pipe_definition(string name, double distance)
    {
        var (record, samples) = await SolidCoreReference.ReadRecord("round_definition_offsets", Reference, "concave-record");
        var face = record.GetProperty("faces")[(int)samples["concave-index"][0]];
        var source = (ProceduralBlendSurface3d)SurfaceConverter.ToKernel(SolidCoreBrepReference.ReadCircularBlendSurface(face));
        var expected = samples[name];
        var offset = source.CreateOffset(distance);
        await Assert.That(source.OffsetCollapses(distance)).IsEqualTo(expected[0] == 1);
        await Assert.That(offset is null).IsEqualTo(expected[0] == 1);
        if (offset is null)
            return;
        var moved = (ProceduralBlendSurface3d)offset;
        var definition = (CircularRoundSurface3d)moved.Definition;
        await Assert.That(Math.Abs(definition.First.SignedOffset)).IsEqualTo(expected[1]).Within(1e-12);
        await Assert.That(moved.ParameterMap).IsEqualTo(source.ParameterMap);
        await Assert.That(moved.Domain).IsEqualTo(source.Domain);
        await Assert.That(ReferenceEquals(definition.Leader, source.Definition.Leader)).IsTrue();
        var uv = new Point2d(source.Domain.U.Evaluate(.45), source.Domain.V.Evaluate(.6));
        var point = moved.Evaluate(uv.X, uv.Y);
        await Assert.That(point.OffsetFrom(new(expected[5], expected[6], expected[7])).Length).IsLessThan(1e-8);
        await AssertNormalDisplacement(source, moved, source.Domain, distance);
    }

    [Test]
    [Arguments("line-out", .5, false)]
    [Arguments("line-in", -.5, false)]
    [Arguments("line-collapse", -2d, false)]
    [Arguments("circle-positive", .25, true)]
    [Arguments("circle-negative", -.25, true)]
    public async Task Should_keep_the_exact_round_and_its_supports(string name, double distance, bool circular)
    {
        var (form, source) = circular ? MakeCircularExactRound() : MakeStraightExactRound();
        var uv = form.ActiveSurfaceBounds.Midpoint;
        await Assert.That(form.TryEvaluateCurvature(uv.X, uv.Y, out _)).IsTrue();
        var sign = ReadBallSide(form, source.Radius);
        var expectedSign = circular ? -1 : 1;
        var signedDistance = distance * sign * expectedSign;
        var reference = await SolidCoreReference.ReadObservations("round_definition_offsets", Reference);
        var expected = reference[name];
        var moved = ExactRoundBuilder.CreateExactRoundOffset(source, form, signedDistance);
        await Assert.That(moved is null).IsEqualTo(expected[0] == 1);
        if (moved is null)
            return;
        await Assert.That(moved.Definition.Radius).IsEqualTo(expected[1]).Within(1e-11);
        await Assert.That(moved.Definition.Class).IsEqualTo(source.Class);
        await Assert.That(moved.Definition.ClassificationCenter).IsEqualTo(source.ClassificationCenter);
        await Assert.That(moved.Form.ActiveSurfaceBounds).IsEqualTo(form.ActiveSurfaceBounds);
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(moved.Definition, moved.Form)).IsTrue();
        await AssertNormalDisplacement(form, moved.Form, form.ActiveSurfaceBounds, signedDistance);
    }

    [Test]
    public async Task Should_keep_a_reversed_and_swapped_chart_through_face_offset()
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1));
        var leader = new LineSegment3d(new(2, 0, 2), new(2, 6, 2));
        var firstSeed = new BSplineCurve2d(1, [new(2, 0), new(2, 6)], [0, 0, 1, 1]);
        var secondSeed = new BSplineCurve2d(1, [new(0, 2), new(6, 2)], [0, 0, 1, 1]);
        var definition = ExactRoundBuilder.CreateCircularRoundSurface(new(first, 2), new(second, 2), leader, firstSeed, secondSeed);
        await Assert.That(definition.TryCreateSplineForm(1e-8, out var fitted)).IsTrue();
        var form = fitted!.NurbsForm.ReverseV().SwapUV().Reparameterize(new(4, 8, 6, 12));
        var map = new ProceduralBlendParameterMap(new(-2, 3), new(.25, -.5), SwapAxes: true);
        var original = new ProceduralBlendSurface3d(definition, form, 1e-8, map);
        var sheet = BrepPrimitives.CreateRectangularSplineSheet(form, null).WithProceduralBlend(new(0), original);
        var (moved, closed) = sheet.OffsetSurfaces([new(0)], .25, 1e-6);
        await Assert.That(closed).IsFalse();
        var result = moved.GetFace(new(0)).ProceduralBlend!;
        await Assert.That(result.ParameterMap).IsEqualTo(map);
        await Assert.That(result.Domain).IsEqualTo(original.Domain);
        await Assert.That(moved.CheckTopology()).IsEmpty();
        await AssertNormalDisplacement(original, result, original.Domain, .25);

        var portable = BrepConverter.ToRecord(moved);
        await Assert.That(BrepConverter.ToKernel(portable, validateTopology: true).GetFace(new(0)).ProceduralBlend!.ParameterMap).IsEqualTo(map);

        var law = new BSplineCurve(1, [new(2, 0, 0), new(2, 0, 0)], [0, 0, 1, 1]);
        var varying = ExactRoundBuilder.CreateCircularRoundSurface(definition.First, definition.Second, leader, firstSeed, secondSeed, law);
        var lawBlend = new ProceduralBlendSurface3d(varying, fitted.NurbsForm, 1e-8);
        await Assert.That(lawBlend.OffsetCollapses(.1)).IsNull();
        var fallback = (OffsetSurface3d)lawBlend.CreateOffset(.1)!;
        await Assert.That(ReferenceEquals(lawBlend, fallback.Basis)).IsTrue();
        var (p, du, dv) = lawBlend.EvaluateWithDerivatives(.5, .5);
        var cross = du.Cross(dv);
        await Assert.That(fallback.Evaluate(.5, .5).OffsetFrom(p.Along(cross, .1 / cross.Length)).Length).IsLessThan(1e-10);
    }

    private static (BSplineSurface Form, ExactRoundFaceLabel Label) MakeStraightExactRound()
    {
        var first = new PlanarSurface3d(new(0, 30, 0), new(0, 0, 1), new(1, 0, 0));
        var second = new PlanarSurface3d(new(0, 0, 20), new(1, 0, 0), new(0, 1, 0));
        if (!ExactRoundBuilder.TryCreateStraightRound(new(first, -2), new(second, -2), new(0, 28, 18), new(40, 28, 18), out var patch))
            throw new InvalidOperationException("The straight fixture must have a round.");
        var label = new ExactRoundFaceLabel(ExactRoundClass.Line,
            new(BlendSupportKind.Plane, Net(first), new(18, 20), -2), new(BlendSupportKind.Plane, Net(second), new(20, 28), -2),
            2, new(20, 28, 18), 1e-8, false, false, null, new(0, 1, SurfaceParameterAxis.U), ExactRoundNetKind.Cylinder);
        return (patch.Surface, label);
    }

    private static (BSplineSurface Form, ExactRoundFaceLabel Label) MakeCircularExactRound()
    {
        var plane = new PlanarSurface3d(new(0, 0, 4), new(1, 0, 0), new(0, 1, 0));
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 3);
        if (!ExactRoundBuilder.TryCreateCircularRound(new(plane, 1), new(cylinder, 1), new(4, 0, 5), Math.PI / 2, out var patch))
            throw new InvalidOperationException("The circular fixture must have a round.");
        var support = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 3, 10).ToBSplineSurface();
        var center = patch.Centerline.Circle.Center.Along(patch.Centerline.Circle.Frame.XAxis, 4);
        var dom = support.ActiveSurfaceBounds;
        var label = new ExactRoundFaceLabel(ExactRoundClass.Circle, new(BlendSupportKind.Plane, Net(plane), new(4, 0), 1),
            new(BlendSupportKind.Cylinder, support, dom.Midpoint, 1), 1, center, 1e-8, false, false, null,
            new(0, 1, SurfaceParameterAxis.U), ExactRoundNetKind.Torus);
        return (patch.Surface, label);
    }

    private static BSplineSurface Net(PlanarSurface3d plane) => new(1, 1,
        [plane.Evaluate(-50, -50), plane.Evaluate(-50, 50), plane.Evaluate(50, -50), plane.Evaluate(50, 50)],
        [-50, -50, 50, 50], [-50, -50, 50, 50]);

    private static int ReadBallSide(BSplineSurface form, double radius)
    {
        var uv = form.ActiveSurfaceBounds.Midpoint;
        if (!form.TryEvaluateCurvature(uv.X, uv.Y, out var curvature))
            throw new InvalidOperationException("The round fixture must have regular curvature.");
        return Math.Abs(curvature.MinimumPrincipalCurvature + 1 / radius) <
            Math.Abs(curvature.MaximumPrincipalCurvature - 1 / radius) ? 1 : -1;
    }

    private static async Task AssertNormalDisplacement(ISurface3d source, ISurface3d moved, Bounds2d domain, double distance)
    {
        foreach (var u in new[] { .2, .45, .75 })
        foreach (var v in new[] { .3, .6, .8 })
        {
            var a = domain.U.Evaluate(u);
            var b = domain.V.Evaluate(v);
            var (point, du, dv) = source.EvaluateWithDerivatives(a, b);
            var cross = du.Cross(dv);
            var expected = point.Along(cross, distance / cross.Length);
            await Assert.That(moved.Evaluate(a, b).OffsetFrom(expected).Length).IsLessThan(1e-8);
        }
    }
}
