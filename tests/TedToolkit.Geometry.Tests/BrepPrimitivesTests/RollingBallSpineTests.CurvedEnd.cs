using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments(false, 2e-6)]
    [Arguments(false, 1e-8)]
    [Arguments(true, 1e-8)]
    public async Task Should_insert_a_round_ending_on_a_cylinder(bool transformed, double tolerance)
    {
        var body = CreateCurvedEndBar(twoCylinders: false);
        var edge = FindEdge(body, p => Math.Abs(p.Y + 5) < 1e-10 && Math.Abs(p.Z - 10) < 1e-10, closed: false);
        var frame = Frame3d.Identity;
        if (transformed)
        {
            await Assert.That(Frame3d.TryCreate(new(8, 7, -2), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
            body = body.Transform(Transform3d.FromFrame(frame));
        }
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, edge, 2, out var rounded, out var roundId, tolerance)).IsTrue();
        await Assert.That(rounded!.IsManifoldSolid).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var measure = BrepOperations.Measure(record, 1e-7);
        var native = await SolidCoreReference.ReadObservations("curved_end_round", "TEDTOOLKIT_CURVED_END_ROUND_REFERENCE");
        var expected = native["cylinder-end"];
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(measure.SurfaceArea - body.GetSurfaceArea(1e-7)).IsEqualTo(expected[1]).Within(2e-4);
        var volume = body.GetVolume(1e-7) - measure.Volume;
        await Assert.That(volume).IsEqualTo(expected[2]).Within(2e-5);
        await Assert.That(restored.GetFaceArea(roundId, 1e-7)).IsEqualTo(expected[3]).Within(2e-4);

        var sectionIntegral = 0d;
        foreach (var node in GaussLegendreRule.GetNodes(32))
        {
            var site = node.MapTo(0, Math.PI / 2);
            var (sine, cosine) = Math.SinCos(site.Location);
            var y = -3 - 2 * sine;
            sectionIntegral += site.Weight * 4 * (1 - cosine) * cosine * Math.Sqrt(400 - y * y);
        }
        await Assert.That(volume).IsEqualTo(sectionIntegral).Within(2e-5);

        var round = restored.GetFace(roundId);
        var curved = 0;
        foreach (var use in restored.GetLoop(round.Loops[0]).Edges.ToArray())
        {
            var other = restored.GetRadialEdgeUses(use.Edge).ToArray().Single(x => x.Face != roundId);
            var cap = restored.GetFace(other.Face);
            if (AffineSurfaceChart.TryCreate(cap.Surface, out _))
                continue;
            curved++;
            var trim = restored.GetLoop(cap.Loops[other.LoopIndex]).GetTrim(other.TrimIndex).ParameterCurve;
            var rib = restored.GetEdge(use.Edge);
            for (var i = 0; i <= 48; i++)
            {
                var fraction = i / 48d;
                var point = rib.Curve.Evaluate(rib.Interval.Evaluate(fraction));
                var onRound = AtFraction(use.ParameterCurve, fraction);
                var onCap = AtFraction(trim, fraction);
                await Assert.That(round.Surface.Evaluate(onRound.X, onRound.Y).OffsetFrom(point).Length).IsLessThan(tolerance);
                await Assert.That(cap.Surface.Evaluate(onCap.X, onCap.Y).OffsetFrom(point).Length).IsLessThan(tolerance);
                var local = frame.ToLocal(point);
                await Assert.That(Math.Abs(double.Hypot(local.X, local.Y) - 20)).IsLessThan(expected[4]);
            }
        }
        await Assert.That(curved).IsEqualTo((int)expected[6]);
        var triangles = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.03) { IncludeCornerNormals = transformed });
        var mesh = HollowCylinderTests.MeasureMesh(triangles);
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        if (transformed)
        {
            await Assert.That(triangles.CornerNormals.Length).IsEqualTo(triangles.Triangles.Length);
            var exported = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: 1e-6)]);
            var part = StepPart21.Parse(exported.Text);
            var representation = part.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
            var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
            var solid = part.Entities.Values.Single(entity => entity.Name == "MANIFOLD_SOLID_BREP").Id;
            var exchanged = new StepGeometryReader(part, context).ReadSolid(solid);
            var roundTrip = BrepConverter.ToKernel(exchanged, validateTopology: true);
            await Assert.That(roundTrip.IsManifoldSolid).IsTrue();
            await Assert.That(roundTrip.GetVolume(1e-7)).IsEqualTo(measure.Volume).Within(2e-5);
        }
    }

    [Test]
    public async Task Should_insert_a_round_ending_on_two_cylinders()
    {
        var body = CreateCurvedEndBar(twoCylinders: true);
        var edge = FindEdge(body, p => Math.Abs(p.Y + 5) < 1e-10 && Math.Abs(p.Z - 10) < 1e-10, closed: false);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, edge, 2, out var rounded, out var roundId)).IsTrue();
        var native = await SolidCoreReference.ReadObservations("curved_end_round", "TEDTOOLKIT_CURVED_END_ROUND_REFERENCE");
        var expected = native["two-cylinder-ends"];
        var record = BrepConverter.ToRecordWithRadialUses(rounded!);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var removed = body.GetVolume(1e-7) - restored.GetVolume(1e-7);
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(restored.GetSurfaceArea(1e-7) - body.GetSurfaceArea(1e-7)).IsEqualTo(expected[1]).Within(4e-4);
        await Assert.That(removed).IsEqualTo(expected[2]).Within(4e-5);
        await Assert.That(removed).IsEqualTo(2 * native["cylinder-end"][2]).Within(4e-5);
        await Assert.That(restored.GetFaceArea(roundId, 1e-7)).IsEqualTo(expected[3]).Within(4e-4);
        var face = restored.GetFace(roundId);
        var count = 0;
        foreach (var use in restored.GetLoop(face.Loops[0]).Edges.ToArray())
        {
            var adjacent = restored.GetRadialEdgeUses(use.Edge).ToArray().Single(other => other.Face != roundId);
            if (!AffineSurfaceChart.TryCreate(restored.GetFace(adjacent.Face).Surface, out _))
                count++;
        }
        await Assert.That(count).IsEqualTo((int)expected[6]);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.03)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    /// <summary>Publishes the paired WR697 end ribs through ordinary selected edges on their held charts.</summary>
    [Test]
    public async Task Should_round_a_selected_edge_between_two_transverse_cylindrical_ends()
    {
        var stock = CreateCurvedEndBar(twoCylinders: true);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(input);
        var guide = FindEdge(stock, p => Math.Abs(p.Y + 5) < 1e-10 && Math.Abs(p.Z - 10) < 1e-10, closed: false);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [new(guide, 2)], out var result, out var made)).IsTrue();
        var record = result ?? throw new InvalidOperationException("The paired-cylinder round was refused.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var rounded = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(rounded.CheckBrep(BrepValidationLevel.Full).IsValid && rounded.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(rounded.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((rounded.Faces.Length, rounded.Edges.Length, rounded.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        for (var index = 0; index < input.Faces.Length; index++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[index])).IsEqualTo(JsonSerializer.Serialize(input.Faces[index]));

        var roundId = made.Single();
        var round = rounded.GetFace(roundId);
        await Assert.That(round.SurfaceLabel is CylinderFaceLabel { Radius: 2 }).IsTrue();
        var ribs = 0;
        foreach (var use in rounded.GetLoop(round.Loops[0]).Edges.ToArray())
        {
            await Assert.That(rounded.TryBoundEdgeTrimGap(use.Edge, 1e-8, out _)).IsTrue();
            var other = rounded.GetRadialEdgeUses(use.Edge).ToArray().Single(item => item.Face != roundId);
            var adjacent = rounded.GetFace(other.Face);
            if (AffineSurfaceChart.TryCreate(adjacent.Surface, out _))
                continue;
            ribs++;
            var trim = rounded.GetLoop(adjacent.Loops[other.LoopIndex]).GetTrim(other.TrimIndex).ParameterCurve;
            var span = rounded.GetEdge(use.Edge).Interval;
            await Assert.That((trim.DomainStart, trim.DomainEnd, use.ParameterCurve.DomainStart, use.ParameterCurve.DomainEnd))
                .IsEqualTo((span.Min, span.Max, span.Min, span.Max));
            await Assert.That(rounded.CheckEdgeGeometry(use.Edge).Issues).IsEqualTo(BrepEdgeGeometryIssues.None);
            await Assert.That(rounded.CheckEdgeTrim(other).Issues).IsEqualTo(BrepEdgeTrimIssues.None);
        }
        await Assert.That(ribs).IsEqualTo(2);

        var native = await SolidCoreReference.ReadObservations("curved_end_round", "TEDTOOLKIT_CURVED_END_ROUND_REFERENCE");
        var observed = native["two-cylinder-ends"];
        await Assert.That(stock.GetVolume(1e-7) - rounded.GetVolume(1e-7)).IsEqualTo(observed[2]).Within(4e-5);
        await Assert.That(rounded.GetSurfaceArea(1e-7) - stock.GetSurfaceArea(1e-7)).IsEqualTo(observed[1]).Within(4e-4);
    }

    [Test]
    public async Task Should_refuse_a_curved_end_round_that_reaches_the_bottom_face()
    {
        var body = CreateCurvedEndBar(twoCylinders: false);
        var edge = FindEdge(body, p => Math.Abs(p.Y + 5) < 1e-10 && Math.Abs(p.Z - 10) < 1e-10, closed: false);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, edge, 11, out var rounded, out _)).IsFalse();
        await Assert.That(rounded).IsNull();
    }

    private static Brep CreateCurvedEndBar(bool twoCylinders)
    {
        var endX = Math.Sqrt(375);
        var first = twoCylinders ? -endX : 0;
        var angle = Math.Asin(.25);
        var circle = new Circle3d(Frame3d.Identity, 20);
        BSplineCurve[] profile =
        [
            new LineSegment3d(new(first, -5, 0), new(endX, -5, 0)).ToBSplineCurve(),
            new CircularArc3d(circle, -angle, angle).ToBSplineCurve(),
            new LineSegment3d(new(endX, 5, 0), new(first, 5, 0)).ToBSplineCurve(),
            twoCylinders ? new CircularArc3d(circle, Math.PI - angle, Math.PI + angle).ToBSplineCurve() :
                new LineSegment3d(new(0, 5, 0), new(0, -5, 0)).ToBSplineCurve(),
        ];
        return BrepPrimitives.CreateLinearSweep(profile, new(0, 0, 1), 10);
    }
}
