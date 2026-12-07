using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("cylinder", false)]
    [Arguments("cylinder", true)]
    [Arguments("frustum", false)]
    [Arguments("hollow-inner", false)]
    [Arguments("concave-boss", false)]
    [Arguments("sphere-shoulder", false)]
    [Arguments("torus-outer", false)]
    public async Task Should_insert_a_manifold_ring_and_remap_its_two_supports(string key, bool transformed)
    {
        var body = RingInsertionBody(key);
        var (edgeRadius, height) = key switch
        {
            "torus-outer" => (8d, 0d),
            "sphere-shoulder" => (4d, 6d),
            _ => (3d, 4d),
        };
        var frame = Frame3d.Identity;
        if (transformed)
        {
            await Assert.That(Frame3d.TryCreate(new(8, 7, -2), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
            body = body.Transform(Transform3d.FromFrame(frame));
        }
        var edge = FindEdge(body, p =>
        {
            var local = frame.ToLocal(p);
            return Math.Abs(local.Z - height) < 1e-8 && Math.Abs(Radial(local) - edgeRadius) < 1e-8;
        }, closed: true);
        var oldFaces = body.Faces.Length;
        await Assert.That(ExactRoundBuilder.TryInsertCircularRound(body, edge, Radius, out var rounded, out var faceId)).IsTrue().Because(key);
        await Assert.That(rounded!.IsManifoldSolid).IsTrue();
        await Assert.That(rounded.Faces.Length).IsEqualTo(oldFaces + 1);
        await Assert.That(rounded.Vertices.Length).IsEqualTo(body.Vertices.Length + 1);
        await Assert.That(rounded.Edges.Length).IsEqualTo(body.Edges.Length + 2);
        await Assert.That(rounded.GetFace(faceId).SurfaceLabel).IsTypeOf<TorusFaceLabel>();
        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var reference = await SolidCoreReference.ReadObservations("ring_insertion", "TEDTOOLKIT_RING_INSERTION_REFERENCE");
        var expected = reference[key];
        var measurements = BrepOperations.Measure(record, 1e-9);
        var areaChange = measurements.SurfaceArea - body.GetSurfaceArea(1e-9);
        await Assert.That(restored.Faces.Length - oldFaces).IsEqualTo((int)expected[0]);
        await Assert.That(areaChange).IsEqualTo(expected[1]).Within(key == "torus-outer" ? 4e-5 : 2e-7);
        await Assert.That(measurements.Volume - body.GetVolume(1e-9)).IsEqualTo(expected[2]).Within(2e-7);
        await Assert.That(restored.GetFaceArea(faceId, 1e-9)).IsEqualTo(expected[3]).Within(2e-7);
        if (key == "torus-outer")
        {
            // Integrate the two circular meridians and subtract the planar annulus that was trimmed away.
            var angle = Math.Asin(1d / 3);
            var center = 6 + Math.Sqrt(2);
            var filletArea = Math.Tau * Radius * (center * (Math.PI / 2 + angle) + Radius * (1 + Math.Sin(angle)));
            var wallLoss = Math.Tau * 2 * (6 * angle + 2 * Math.Sin(angle));
            var capLoss = Math.PI * (64 - center * center);
            await Assert.That(areaChange).IsEqualTo(filletArea - wallLoss - capLoss).Within(2e-7);
        }
        var inserted = restored.GetFace(faceId);
        var loop = restored.GetLoop(inserted.Loops[0]);
        var rails = loop.Edges.ToArray().Where(use =>
        {
            var spatial = restored.GetEdge(use.Edge);
            return spatial.StartVertex == spatial.EndVertex;
        }).ToArray();
        await Assert.That(rails.Length).IsEqualTo(2);
        foreach (var rail in rails)
        {
            var adjacent = restored.GetRadialEdgeUses(rail.Edge).ToArray().Single(use => use.Face != faceId);
            var neighbor = restored.GetFace(adjacent.Face);
            var trim = restored.GetLoop(neighbor.Loops[adjacent.LoopIndex]).GetTrim(adjacent.TrimIndex);
            foreach (var fraction in new[] { 0, .19, .42, .71, 1 })
            {
                var first = AtFraction(rail.ParameterCurve, fraction);
                var second = AtFraction(trim.ParameterCurve, fraction);
                var a = inserted.Surface.Evaluate(first.X, first.Y);
                var b = neighbor.Surface.Evaluate(second.X, second.Y);
                await Assert.That(a.OffsetFrom(b).Length).IsLessThan(1e-8);
                await Assert.That(inserted.Surface.TryEvaluateNormal(first.X, first.Y, out var n)).IsTrue();
                await Assert.That(neighbor.Surface.TryEvaluateNormal(second.X, second.Y, out var m)).IsTrue();
                await Assert.That(Math.Abs(n.Dot(m))).IsGreaterThan(1 - 1e-9);
            }
        }
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)
        {
            RefineSurfaceInterior = true,
        }));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(key is "hollow-inner" or "torus-outer" ? 0 : 2);
        if (transformed)
        {
            var exported = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: 1e-7)]);
            var part = StepPart21.Parse(exported.Text);
            var representation = part.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
            var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
            var solid = part.Entities.Values.Single(entity => entity.Name == "MANIFOLD_SOLID_BREP").Id;
            var exchanged = new StepGeometryReader(part, context).ReadSolid(solid);
            var roundTrip = BrepConverter.ToKernel(exchanged, validateTopology: true);
            await Assert.That(roundTrip.IsManifoldSolid).IsTrue();
            await Assert.That(roundTrip.GetVolume(1e-9)).IsEqualTo(measurements.Volume).Within(2e-7);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_insert_the_elliptic_ring_as_a_closed_solid(bool transformed)
    {
        const double bound = 3e-4;
        var (body, edge) = CreateEllipticRim();
        if (transformed)
        {
            await Assert.That(Frame3d.TryCreate(new(8, 7, -2), new(.6, .8, 0), new(-.48, .36, .8), out var frame)).IsTrue();
            body = body.Transform(Transform3d.FromFrame(frame));
        }
        await Assert.That(ExactRoundBuilder.TryInsertClosedRound(body, edge, Radius, bound, out var rounded, out var faceId)).IsTrue();
        await Assert.That(rounded!.IsManifoldSolid).IsTrue();
        await Assert.That(rounded.Faces.Length).IsEqualTo(body.Faces.Length + 1);
        await Assert.That(rounded.Vertices.Length).IsEqualTo(body.Vertices.Length + 1);
        await Assert.That(rounded.Edges.Length).IsEqualTo(body.Edges.Length + 2);

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var inserted = restored.GetFace(faceId);
        await Assert.That(inserted.ProceduralBlend).IsNotNull();
        var reference = await SolidCoreReference.ReadObservations("ring_insertion", "TEDTOOLKIT_RING_INSERTION_REFERENCE");
        var expected = reference["elliptic-rim"];
        var perimeter = EllipticPerimeter();
        // Integrate the removed corner in the moving normal plane of the ellipse.
        var removedArea = Radius * Radius * (1 - Math.PI / 4);
        var removedInwardMoment = Radius * Radius * Radius * (5d / 6 - Math.PI / 4);
        var exactVolumeChange = -perimeter * removedArea + Math.Tau * removedInwardMoment;
        await Assert.That(expected[2]).IsEqualTo(exactVolumeChange).Within(1e-8);
        var measurements = BrepOperations.Measure(record, 1e-8);
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(measurements.SurfaceArea - body.GetSurfaceArea(1e-8)).IsEqualTo(expected[1]).Within(3e-4);
        await Assert.That(measurements.Volume - body.GetVolume(1e-8)).IsEqualTo(expected[2]).Within(1e-4);
        await Assert.That(restored.GetFaceArea(faceId, 1e-8)).IsEqualTo(expected[3]).Within(2e-4);

        var loop = restored.GetLoop(inserted.Loops[0]);
        var rails = loop.Edges.ToArray().Where(use => restored.GetEdge(use.Edge).StartVertex == restored.GetEdge(use.Edge).EndVertex).ToArray();
        await Assert.That(rails.Length).IsEqualTo(2);
        foreach (var rail in rails)
        {
            var adjacent = restored.GetRadialEdgeUses(rail.Edge).ToArray().Single(use => use.Face != faceId);
            var neighbor = restored.GetFace(adjacent.Face);
            var trim = restored.GetLoop(neighbor.Loops[adjacent.LoopIndex]).GetTrim(adjacent.TrimIndex);
            foreach (var fraction in new[] { 0, .19, .25, .42, .5, .71, .75, 1 })
            {
                var u = AtFraction(rail.ParameterCurve, fraction);
                var v = AtFraction(trim.ParameterCurve, fraction);
                var a = inserted.Surface.Evaluate(u.X, u.Y);
                var b = neighbor.Surface.Evaluate(v.X, v.Y);
                await Assert.That(a.OffsetFrom(b).Length).IsLessThan(bound);
                var (_, du, dv) = inserted.ProceduralBlend!.EvaluateWithDerivatives(u.X, u.Y);
                await Assert.That(du.Cross(dv).TryNormalizeDirection(out var n)).IsTrue();
                await Assert.That(neighbor.Surface.TryEvaluateNormal(v.X, v.Y, out var m)).IsTrue();
                await Assert.That(Math.Abs(n.Dot(m))).IsGreaterThan(1 - 1e-8);
            }
        }

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        if (transformed)
        {
            var exported = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: bound)]);
            var part = StepPart21.Parse(exported.Text);
            var representation = part.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
            var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
            var solid = part.Entities.Values.Single(entity => entity.Name == "MANIFOLD_SOLID_BREP").Id;
            var exchanged = new StepGeometryReader(part, context).ReadSolid(solid);
            var roundTrip = BrepConverter.ToKernel(exchanged, validateTopology: true);
            await Assert.That(roundTrip.IsManifoldSolid).IsTrue();
            await Assert.That(roundTrip.GetVolume(1e-8)).IsEqualTo(measurements.Volume).Within(1e-4);
        }
    }

    [Test]
    public async Task Should_decline_an_elliptic_round_past_the_extrusion()
    {
        var ellipse = new Ellipse3d(Frame3d.Identity, 3, 2).ToBSplineCurve();
        var body = BrepPrimitives.CreateLinearSweep([ellipse], new(0, 0, 1), .25);
        var edge = FindEdge(body, p => Math.Abs(p.Z - .25) < 1e-10, closed: true);
        await Assert.That(body.TryTraceRollingBallSpine(edge, Radius, out _)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertClosedRound(body, edge, Radius, 3e-4, out var rounded, out _)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(body.IsManifoldSolid).IsTrue();
    }

    [Test]
    [Arguments(1.3, true)]
    [Arguments(.15, false)]
    public async Task Should_keep_a_clear_aperture_in_the_elliptic_cap(double inset, bool clear)
    {
        var outer = new Ellipse3d(Frame3d.Identity, 3, 2).ToBSplineCurve();
        var inner = new Ellipse3d(Frame3d.Identity, 3 - inset, 2 - inset).ToBSplineCurve().Reverse();
        var body = BrepPrimitives.CreateLinearSweep([outer, inner], new(0, 0, 1), 4);
        var edge = FindEdge(body, p => Math.Abs(p.Z - 4) < 1e-10 &&
            Math.Abs(p.X * p.X / 9 + p.Y * p.Y / 4 - 1) < 1e-10, closed: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertClosedRound(body, edge, Radius, 3e-4, out var rounded, out _)).IsEqualTo(clear);
        if (!clear)
        {
            await Assert.That(rounded).IsNull();
            return;
        }

        var record = BrepConverter.ToRecordWithRadialUses(rounded!);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.IsManifoldSolid).IsTrue();
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(0);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_decline_a_round_which_consumes_a_retained_wall_or_cap(bool thinWall)
    {
        var height = thinWall ? 4 : .25;
        var body = thinWall ? BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, height, 3, 3.3, 0, 360) :
            BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, height);
        var edge = FindEdge(body, p => Math.Abs(p.Z - height) < 1e-10 && Math.Abs(Radial(p) - 3) < 1e-10, closed: true);
        // The geometric contact still exists on the underlying supports.
        await Assert.That(body.TryTraceRollingBallSpine(edge, Radius, out _)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertCircularRound(body, edge, Radius, out var rounded, out _)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(body.IsManifoldSolid).IsTrue();
    }

    [Test]
    [Arguments(3.12, false)]
    [Arguments(7.12, true)]
    public async Task Should_respect_clearance_to_another_closed_component(double x, bool clear)
    {
        var shoulder = CreateShoulder();
        var obstacle = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, -.025, 4.12)), .06, .05, .06);
        var body = BrepStitcher.StitchAndOrient([shoulder, obstacle]);
        var edge = FindEdge(body, p => Math.Abs(p.Z - 4) < 1e-10 && Math.Abs(Radial(p) - 3) < 1e-10, closed: true);
        await Assert.That(body.GetMaterialCensus().SolidCount).IsEqualTo(2);
        await Assert.That(body.TryTraceRollingBallSpine(edge, Radius, out _)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertCircularRound(body, edge, Radius, out var rounded, out _)).IsEqualTo(clear);
        if (clear)
        {
            await Assert.That(rounded!.GetMaterialCensus().SolidCount).IsEqualTo(2);
            await Assert.That(rounded.IsManifoldSolid).IsTrue();
        }
        else
        {
            await Assert.That(rounded).IsNull();
        }
    }

    private static Brep RingInsertionBody(string key) => key switch
    {
        "cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4),
        "frustum" => BrepPrimitives.CreateCone(Frame3d.Identity, 5, 3, 4),
        "hollow-inner" => BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 3, 6, 0, 360),
        "concave-boss" => CreateShoulder(),
        "sphere-shoulder" => CreateSphericalShoulder(),
        "torus-outer" => CreateHalfTorus(),
        _ => throw new ArgumentOutOfRangeException(nameof(key)),
    };

    private static Brep CreateHalfTorus()
    {
        Frame3d.TryCreate(new(6, 0, 0), new(1, 0, 0), new(0, 0, 1), out var meridian);
        var arc = new CircularArc3d(new(meridian, 2), 0, Math.PI).ToBSplineCurve();
        var closing = new LineSegment3d(arc.Evaluate(arc.DomainEnd), arc.Evaluate(arc.DomainStart)).ToBSplineCurve();
        return BrepPrimitives.CreateRotationalSweep([arc, closing], default, new(0, 0, 1), 360);
    }

    private static Brep CreateSphericalShoulder()
    {
        Frame3d.TryCreate(new(0, 0, 3), new(1, 0, 0), new(0, 0, 1), out var meridian);
        var cap = new CircularArc3d(new(meridian, 5), Math.Atan2(3, 4), Math.PI / 2).ToBSplineCurve();
        var bottom = new LineSegment3d(default, new(4, 0, 0)).ToBSplineCurve();
        var wall = new LineSegment3d(new(4, 0, 0), cap.Evaluate(cap.DomainStart)).ToBSplineCurve();
        return BrepPrimitives.CreateRotationalSweep([bottom, wall, cap], default, new(0, 0, 1), 360);
    }

    private static Point3d AtFraction(ICurve3d curve, double fraction) =>
        curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, fraction));
}
