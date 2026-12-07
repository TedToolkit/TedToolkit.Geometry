using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_insert_a_concave_circular_round_between_two_tangent_planes(bool rotated)
    {
        var (body, frame) = await ReadTangentEndBody(rotated);
        var selected = FindTangentEndEdge(body, frame, new(40, 16, 10), new(40, 0, 10));
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, selected, 2, out var rounded, out var inserted)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, selected, 11, out var consumed, out _)).IsFalse();
        await Assert.That(consumed).IsNull();

        var record = BrepConverter.ToRecordWithRadialUses(rounded!);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var native = await SolidCoreReference.ReadObservations("tangent_end_round", "TEDTOOLKIT_TANGENT_END_ROUND_SOLIDCORE_REFERENCE");
        var expected = native["concave-measures"];
        var measures = BrepOperations.Measure(record, 1e-9);
        var areaChange = measures.SurfaceArea - body.GetSurfaceArea(1e-9);
        var volumeChange = measures.Volume - body.GetVolume(1e-9);
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        // Native face integration differs from the section integral by about 3.8e-6.
        await Assert.That(areaChange).IsEqualTo(expected[1]).Within(5e-6);
        await Assert.That(volumeChange).IsEqualTo(expected[2]).Within(3e-6);
        var integral = MeasureConcaveTangentStrip();
        await Assert.That(areaChange).IsEqualTo(integral.Area).Within(3e-8);
        await Assert.That(volumeChange).IsEqualTo(integral.Volume).Within(3e-8);
        var round = restored.GetFace(inserted);
        await Assert.That(round.SurfaceLabel).IsTypeOf<TorusFaceLabel>();
        var edges = restored.GetLoop(round.Loops[0]).Edges.ToArray();
        foreach (var use in edges)
            await CheckTangentRoundLifts(restored, use.Edge);
        foreach (var (key, y) in new[] { ("concave-front-rib", 0d), ("concave-back-rib", 16d) })
        {
            var use = edges.Single(use =>
            {
                var edge = restored.GetEdge(use.Edge);
                var a = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Min));
                var b = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Max));
                return Math.Abs(a.Y - y) + Math.Abs(b.Y - y) < 1e-7;
            });
            var rib = (BSplineCurve)restored.GetEdge(use.Edge).Curve;
            var tangentAt = frame.ToLocal(rib.ControlPoints[0]).Z > 11 ? rib.DomainStart : rib.DomainEnd;
            var (contact, derivative) = rib.EvaluateWithDerivative(tangentAt);
            var tangent = frame.ToLocal(derivative);
            await Assert.That(frame.ToLocal(contact).OffsetFrom(new(40, y, 12)).Length).IsLessThan(1e-8);
            await Assert.That(Math.Abs(tangent.X)).IsGreaterThan(1);
            await Assert.That(tangent.Z / tangent.X).IsEqualTo(.5).Within(2e-3);
            var row = native[key];
            for (var i = 0; i < row.Length; i += 3)
            {
                var point = frame.ToWorld(new Point3d(row[i], row[i + 1], row[i + 2]));
                var drop = rib.SolvePoint(point, new(SingleResult: true)).Single();
                await Assert.That(drop.Distance).IsLessThan(2e-7);
            }
        }
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_insert_a_straight_round_at_a_tangent_cylindrical_seam(bool rotated)
    {
        var (body, frame) = await ReadTangentEndBody(rotated);
        var selected = FindTangentEndEdge(body, frame, new(0, 0, 10), new(40, 0, 10));
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, selected, 2, out var rounded, out var inserted)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, selected, 11, out var consumed, out _)).IsFalse();
        await Assert.That(consumed).IsNull();
        var record = BrepConverter.ToRecordWithRadialUses(rounded!);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var native = await SolidCoreReference.ReadObservations("tangent_end_round", "TEDTOOLKIT_TANGENT_END_ROUND_SOLIDCORE_REFERENCE");
        var expected = native["front-measures"];
        var measures = BrepOperations.Measure(record, 1e-9);
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(measures.SurfaceArea - body.GetSurfaceArea(1e-9)).IsEqualTo(expected[1]).Within(3e-6);
        await Assert.That(measures.Volume - body.GetVolume(1e-9)).IsEqualTo(expected[2]).Within(3e-6);
        var round = restored.GetFace(inserted);
        await Assert.That(round.SurfaceLabel).IsTypeOf<CylinderFaceLabel>();
        var tangentRib = restored.GetLoop(round.Loops[0]).Edges.ToArray().Single(use =>
            restored.GetRadialEdgeUses(use.Edge).ToArray().Any(side => side.Face != inserted &&
                restored.GetFace(side.Face).SurfaceLabel is CylinderFaceLabel));
        var rib = (BSplineCurve)restored.GetEdge(tangentRib.Edge).Curve;
        await CheckTangentRoundLifts(restored, tangentRib.Edge);
        var samples = native["front-rib"];
        for (var i = 0; i < samples.Length; i += 3)
        {
            var point = frame.ToWorld(new Point3d(samples[i], samples[i + 1], samples[i + 2]));
            var drop = rib.SolvePoint(point, new(SingleResult: true)).Single();
            await Assert.That(drop.Distance).IsLessThan(2e-7);
        }
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
    }

    private static async Task CheckTangentRoundLifts(Brep body, BrepEdgeId edgeId)
    {
        var edge = body.GetEdge(edgeId);
        var uses = body.GetRadialEdgeUses(edgeId).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        foreach (var use in uses)
        {
            var face = body.GetFace(use.Face);
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            for (var i = 0; i <= 16; i++)
            {
                var fraction = i / 16d;
                var uv = AtFraction(trim, fraction);
                var point = face.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(point.OffsetFrom(edge.Curve.Evaluate(edge.Interval.Evaluate(fraction))).Length).IsLessThan(1e-8);
            }
        }
    }

    private static (double Area, double Volume) MeasureConcaveTangentStrip()
    {
        const double supportRadius = 8;
        const double radius = 2;
        const int slices = 2048;
        const double step = (Math.PI / 2) / slices;
        var area = 0d;
        var volume = 0d;
        for (var i = 0; i <= slices; i++)
        {
            var angle = i * step;
            var half = Math.Sin(angle / 2);
            var radial = supportRadius + 2 * radius * half * half;
            var reach = Math.Sqrt(2 * radius) * half * Math.Sqrt(radial + supportRadius);
            var reachSpeed = Math.Sqrt(2 * radius) * radial * Math.Cos(angle / 2) / Math.Sqrt(radial + supportRadius);
            var weight = (i == 0 || i == slices ? 1 : i % 2 == 0 ? 2 : 4) * step / 3;
            var sweep = Math.PI - 2 * Math.Atan2(reach, supportRadius);
            area += weight * (radius * radial * sweep + 2 * radius * (1 - Math.Sin(angle)) * reachSpeed);
            volume += weight * radius * Math.Cos(angle) * AreaBetweenArcs(radial, reach);
        }
        var outer = supportRadius + radius;
        var planar = AreaBetweenArcs(outer, Math.Sqrt((outer - supportRadius) * (outer + supportRadius)));
        return (area - planar - Math.PI * supportRadius * radius, volume);

        static double AreaBetweenArcs(double radial, double reach) =>
            supportRadius * reach + radial * radial * Math.Atan2(supportRadius, reach) - Math.PI * supportRadius * supportRadius / 2;
    }

    private static async Task<(Brep Body, Frame3d Frame)> ReadTangentEndBody(bool rotated, string source = "tangent-end-source.stp")
    {
        var sourcePath = Path.Combine(AppContext.BaseDirectory, "Reference", source);
        var step = StepPart21.Parse(await File.ReadAllTextAsync(sourcePath));
        var solid = step.Entities.Values.Single(entity => entity.Name == "MANIFOLD_SOLID_BREP").Id;
        var original = new StepGeometryReader(step).ReadSolid(solid);
        var frame = Frame3d.Identity;
        if (rotated)
            await Assert.That(Frame3d.TryCreate(new(5, -2, 7), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var body = BrepConverter.ToKernel(original, validateTopology: true).Transform(Transform3d.FromFrame(frame));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        return (body, frame);
    }

    private static BrepEdgeId FindTangentEndEdge(Brep body, Frame3d frame, Point3d first, Point3d second) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var edge = body.GetEdge(id);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                return false;
            var a = frame.ToLocal(body.GetVertex(start).Point);
            var b = frame.ToLocal(body.GetVertex(end).Point);
            return Matches(a, b) || Matches(b, a);

            bool Matches(Point3d from, Point3d to) =>
                from.OffsetFrom(first).Length < 1e-8 && to.OffsetFrom(second).Length < 1e-8;
        });
}
