using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("box")]
    [Arguments("convex-rim")]
    [Arguments("concave-rim")]
    [Arguments("elliptic-rim")]
    public async Task Should_construct_the_native_round_preview_from_the_traced_rails(string key)
    {
        const double bound = 3e-4;
        var (body, id) = SheetSource(key);
        await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var spine)).IsTrue();
        await Assert.That(spine!.TryCreateCircularRoundSurface(out var definition)).IsTrue();
        var native = await SolidCoreReference.ReadObservations("rolling_ball_spines", "TEDTOOLKIT_ROLLING_BALL_SPINES_REFERENCE");
        var samples = native[$"{key}-section-midpoints"];
        await Assert.That(samples.Length).IsEqualTo(18);

        for (var i = 0; i < samples.Length; i += 6)
        {
            var parameter = ReadParameter(i);
            await Assert.That(spine.TryEvaluate(parameter, out var contact)).IsTrue();
            var sectionMidpoint = definition!.Evaluate(parameter, .5);
            await AssertPoint(definition.Evaluate(parameter, 0), contact.FirstContact, "first rail");
            await AssertPoint(definition.Evaluate(parameter, 1), contact.SecondContact, "second rail");
            await Assert.That(sectionMidpoint.OffsetFrom(ReadPoint(i + 3)).Length).IsLessThan(2e-6);
        }

        if (key == "elliptic-rim")
        {
            var guide = (BSplineCurve)body.GetEdge(id).Curve;
            var knots = guide.Knots.ToArray();
            for (var i = 0; i < samples.Length; i += 6)
            {
                var parameter = ReadParameter(i);
                var span = SplineBasis.FindSpan(knots, guide.Degree, parameter);
                var trim = new ParameterInterval(double.Lerp(knots[span], parameter, .65), double.Lerp(knots[span + 1], parameter, .65));
                await Assert.That(spine.TryCreateRoundSheet(bound, out var patch, trim)).IsTrue().Because($"elliptic span {span}");
                var trimmedRecord = BrepConverter.ToRecord(patch!);
                var restoredTrim = BrepConverter.ToKernel(trimmedRecord, validateTopology: true);
                var round = restoredTrim.GetFace(new(0)).ProceduralBlend!;
                await Assert.That(round.Domain.U).IsEqualTo(trim);
                await Assert.That(round.Evaluate(parameter, .5).OffsetFrom(ReadPoint(i + 3)).Length).IsLessThan(2e-6);
            }
        }

        await Assert.That(spine.TryCreateRoundSheet(bound, out var sheet)).IsTrue().Because(key);
        await Assert.That(sheet!.Faces.Length).IsEqualTo(1);
        await Assert.That(sheet.Edges.Length).IsEqualTo(spine.IsClosed ? 3 : 4);
        var record = BrepConverter.ToRecordWithRadialUses(sheet);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var face = restored.GetFace(new(0));
        if (spine.IsClosed && key != "elliptic-rim")
            await Assert.That(face.SurfaceLabel).IsTypeOf<TorusFaceLabel>();
        else
            await Assert.That(face.ProceduralBlend).IsNotNull();
        for (var i = 0; i < samples.Length; i += 6)
        {
            var parameter = ReadParameter(i);
            var expected = ReadPoint(i + 3);
            var exact = (ISurface3d?)face.ProceduralBlend ?? face.Surface;
            await Assert.That(exact.Evaluate(parameter, .5).OffsetFrom(expected).Length).IsLessThan(2e-6);
            await Assert.That(face.Surface.Evaluate(parameter, .5).OffsetFrom(expected).Length).IsLessThan(bound + 2e-6);
        }
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.025));
        await Assert.That(mesh.Triangles.Length).IsGreaterThan(0);
        if (spine.IsClosed)
        {
            var seam = Enumerable.Range(0, restored.Edges.Length).Select(i => new BrepEdgeId(i))
                .Single(edge => restored.GetRadialEdgeUses(edge).Length == 2);
            await Assert.That(restored.GetRadialEdgeUses(seam)[0].Face).IsEqualTo(restored.GetRadialEdgeUses(seam)[1].Face);
            if (key == "elliptic-rim")
            {
                await AssertEllipticJoins(body, id, face.Surface, face.ProceduralBlend!,
                    native["elliptic-rim-closed-section-midpoints"], bound);
                var insertion = await SolidCoreReference.ReadObservations("ring_insertion", "TEDTOOLKIT_RING_INSERTION_REFERENCE");
                var nativeRoundArea = insertion["elliptic-rim"][3];
                await Assert.That(nativeRoundArea).IsEqualTo(EllipticRoundArea()).Within(1e-8);
                await Assert.That(BrepOperations.Measure(record, 1e-8).SurfaceArea).IsEqualTo(nativeRoundArea).Within(2e-4);
                var measures = HollowCylinderTests.MeasureMesh(mesh);
                await Assert.That(measures.Euler).IsEqualTo(0);
                await Assert.That(measures.InvalidEdges).IsEqualTo(0);
                await Assert.That(measures.OpenEdges).IsEqualTo(mesh.EdgeVertices.Where((_, index) => index != seam.Index)
                    .Sum(rail => rail.Length - 1));
            }
        }

        Point3d ReadPoint(int i) => new(samples[i], samples[i + 1], samples[i + 2]);
        double ReadParameter(int i) => body.ClosestPointOnEdge(id, ReadPoint(i), 1e-10)!.Value.EdgeParameter!.Value;
    }

    private static double EllipticPerimeter()
    {
        var perimeter = 0d;
        foreach (var node in GaussLegendreRule.GetNodes(32))
        {
            var sample = node.MapTo(0, Math.PI / 2);
            var (sine, cosine) = Math.SinCos(sample.Location);
            perimeter += 4 * sample.Weight * double.Hypot(3 * sine, 2 * cosine);
        }
        return perimeter;
    }

    // Normal offsets shorten the perimeter by 2π times their inward distance.
    private static double EllipticRoundArea() =>
        Radius * Math.PI / 2 * EllipticPerimeter() - Math.Tau * Radius * Radius * (Math.PI / 2 - 1);

    private static async Task AssertEllipticJoins(Brep body, BrepEdgeId id, ISurface3d form, ProceduralBlendSurface3d exact,
        double[] sections, double bound)
    {
        await Assert.That(sections.Length).IsEqualTo(48);
        for (var i = 0; i < sections.Length; i += 6)
        {
            var source = new Point3d(sections[i], sections[i + 1], sections[i + 2]);
            var expected = new Point3d(sections[i + 3], sections[i + 4], sections[i + 5]);
            var parameter = body.ClosestPointOnEdge(id, source, 1e-10)!.Value.EdgeParameter!.Value;
            await Assert.That(exact.Evaluate(parameter, .5).OffsetFrom(expected).Length).IsLessThan(2e-6);
            await Assert.That(form.Evaluate(parameter, .5).OffsetFrom(expected).Length).IsLessThan(bound + 2e-6);
        }

        var guide = (BSplineCurve)body.GetEdge(id).Curve;
        var knots = guide.Knots.ToArray().Distinct().ToArray();
        await Assert.That(knots.Length).IsEqualTo(5);
        foreach (var knot in knots.Skip(1))
        foreach (var across in new[] { 0d, .25, .5, .75, 1d })
        {
            var other = knot == knots[^1] ? knots[0] : knot;
            var left = exact.EvaluateWithDerivatives(knot, across, SplineKnotSide.Left);
            var right = exact.EvaluateWithDerivatives(other, across, SplineKnotSide.Right);
            await AssertPoint(left.Point, right.Point, "elliptic contact section joins");
            await Assert.That(left.DerivativeU.Cross(right.DerivativeU).Length /
                (left.DerivativeU.Length * right.DerivativeU.Length)).IsLessThan(1e-8);
            await Assert.That(left.DerivativeU.Dot(right.DerivativeU)).IsGreaterThan(0);
            await Assert.That(form.Evaluate(knot, across).OffsetFrom(left.Point).Length).IsLessThan(bound);
        }
    }

    [Test]
    public async Task Should_trim_the_round_to_the_requested_edge_interval()
    {
        var (body, id) = SheetSource("box");
        var edge = body.GetEdge(id);
        var trim = new ParameterInterval(edge.Interval.Evaluate(.21), edge.Interval.Evaluate(.79));
        await Assert.That(body.TryTraceRollingBallSpine(id, Radius, out var spine)).IsTrue();
        await Assert.That(spine!.TryCreateRoundSheet(1e-7, out var sheet, trim)).IsTrue();
        var blend = sheet!.GetFace(new(0)).ProceduralBlend!;
        await Assert.That(blend.Domain.U).IsEqualTo(trim);
        await Assert.That(sheet.Edges.Length).IsEqualTo(4);
        foreach (var parameter in new[] { trim.Min, trim.Max })
        {
            await Assert.That(spine.TryEvaluate(parameter, out var contact)).IsTrue();
            await AssertPoint(blend.Evaluate(parameter, 0), contact.FirstContact, "first trimmed endpoint");
            await AssertPoint(blend.Evaluate(parameter, 1), contact.SecondContact, "second trimmed endpoint");
        }
        var expectedArea = 7 * .58 * Math.PI * Radius / 2;
        await Assert.That(sheet.GetSurfaceArea()).IsEqualTo(expectedArea).Within(1e-6);
    }

    private static (Brep Body, BrepEdgeId Edge) SheetSource(string key)
    {
        if (key == "elliptic-rim")
            return CreateEllipticRim();
        var round = key != "box";
        var body = key switch
        {
            "box" => BrepPrimitives.CreateBox(Frame3d.Identity, 7, 5, 4),
            "convex-rim" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4),
            _ => CreateShoulder(),
        };
        var edge = FindEdge(body, p => Math.Abs(p.Z - 4) < 1e-10 &&
            (round ? Math.Abs(Radial(p) - 3) < 1e-10 : Math.Abs(p.Y) < 1e-10), round);
        return (body, edge);
    }
}
