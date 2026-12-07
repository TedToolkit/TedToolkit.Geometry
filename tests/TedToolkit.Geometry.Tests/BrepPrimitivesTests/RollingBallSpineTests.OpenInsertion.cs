using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("acute-prism")]
    [Arguments("obtuse-prism")]
    [Arguments("tilted-prism")]
    [Arguments("concave-prism")]
    public async Task Should_insert_an_open_round_and_cut_it_at_both_caps(string key)
    {
        var concave = key == "concave-prism";
        var angle = key switch
        {
            "concave-prism" => Math.PI / 2,
            "obtuse-prism" => 2 * Math.PI / 3,
            _ => Math.PI / 3,
        };
        var step = key == "tilted-prism" ? new Vector3d(.25, .2, 1) : new(0, 0, 1);
        await Assert.That(step.TryNormalizeDirection(out var axis)).IsTrue();
        var (body, edge) = concave ? CreateRoundPrism([default, new(8, 0, 0), new(8, 2, 0), new(2, 2, 0),
            new(2, 8, 0), new(0, 8, 0)], axis, new(2, 2, 0)) : CreateRoundPrism(angle, axis, 8);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, edge, Radius, out var rounded, out var inserted)).IsTrue();
        await Assert.That(rounded!.IsManifoldSolid).IsTrue();
        await Assert.That(rounded.Vertices.Length).IsEqualTo(body.Vertices.Length + 2);
        await Assert.That(rounded.Edges.Length).IsEqualTo(body.Edges.Length + 3);
        await Assert.That(rounded.Faces.Length).IsEqualTo(body.Faces.Length + 1);

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        var face = restored.GetFace(inserted);
        await Assert.That(face.SurfaceLabel).IsTypeOf<CylinderFaceLabel>();
        var native = await SolidCoreReference.ReadObservations("open_edge_rounds", "TEDTOOLKIT_OPEN_EDGE_ROUNDS_REFERENCE");
        var expected = native[key];
        var actual = BrepOperations.Measure(record, 1e-9);
        var area = restored.GetFaceArea(inserted, 1e-9);
        var volumeChange = actual.Volume - body.GetVolume(1e-9);
        await Assert.That(restored.Faces.Length - body.Faces.Length).IsEqualTo((int)expected[0]);
        await Assert.That(actual.SurfaceArea - body.GetSurfaceArea(1e-9)).IsEqualTo(expected[1]).Within(2e-7);
        await Assert.That(volumeChange).IsEqualTo(expected[2]).Within(2e-7);
        await Assert.That(area).IsEqualTo(expected[3]).Within(2e-7);

        // The circular cross-section lives in the plane normal to the extrusion, even for inclined caps.
        var a = Across(new(1, 0, 0));
        var b = Across(new(Math.Cos(angle), Math.Sin(angle), 0));
        var dihedral = Math.Atan2(a.Cross(b).Length, a.Dot(b));
        var sweep = Math.PI - dihedral;
        await Assert.That(area).IsEqualTo(4 * Radius * sweep).Within(1e-7);
        var cornerVolume = 4 * Radius * Radius * (1 / Math.Tan(dihedral / 2) - sweep / 2);
        await Assert.That(volumeChange).IsEqualTo(concave ? cornerVolume : -cornerVolume).Within(1e-7);

        var loop = restored.GetLoop(face.Loops[0]);
        await Assert.That(loop.Edges.Length).IsEqualTo(4);
        var rails = 0;
        var caps = 0;
        foreach (var use in loop.Edges.ToArray())
        {
            var adjacent = restored.GetRadialEdgeUses(use.Edge).ToArray().Single(other => other.Face != inserted);
            var neighbor = restored.GetFace(adjacent.Face);
            var trim = restored.GetLoop(neighbor.Loops[adjacent.LoopIndex]).GetTrim(adjacent.TrimIndex);
            var uv0 = AtFraction(use.ParameterCurve, 0);
            var uv1 = AtFraction(use.ParameterCurve, 1);
            var alongRail = uv0.Y == uv1.Y;
            if (alongRail)
                rails++;
            else
                caps++;
            foreach (var fraction in new[] { 0d, .17, .49, .83, 1d })
            {
                var uv = AtFraction(use.ParameterCurve, fraction);
                var other = AtFraction(trim.ParameterCurve, fraction);
                var point = face.Surface.Evaluate(uv.X, uv.Y);
                await AssertPoint(neighbor.Surface.Evaluate(other.X, other.Y), point, "shared support lift");
                var spatial = restored.GetEdge(use.Edge);
                await AssertPoint(spatial.Curve.Evaluate(spatial.Interval.Evaluate(fraction)), point, "shared edge");
                if (alongRail)
                {
                    await Assert.That(face.Surface.TryEvaluateNormal(uv.X, uv.Y, out var n)).IsTrue();
                    await Assert.That(neighbor.Surface.TryEvaluateNormal(other.X, other.Y, out var m)).IsTrue();
                    await Assert.That(Math.Abs(n.Dot(m))).IsGreaterThan(1 - 1e-8);
                }
            }
        }
        await Assert.That(rails).IsEqualTo(2);
        await Assert.That(caps).IsEqualTo(2);

        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        if (key == "tilted-prism")
        {
            var exported = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: 1e-7)]);
            var part = StepPart21.Parse(exported.Text);
            var representation = part.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
            var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
            var solid = part.Entities.Values.Single(entity => entity.Name == "MANIFOLD_SOLID_BREP").Id;
            var exchanged = new StepGeometryReader(part, context).ReadSolid(solid);
            var roundTrip = BrepConverter.ToKernel(exchanged, validateTopology: true);
            await Assert.That(roundTrip.IsManifoldSolid).IsTrue();
            await Assert.That(roundTrip.GetVolume(1e-9)).IsEqualTo(actual.Volume).Within(2e-7);
        }

        Vector3d Across(Vector3d direction) => direction.Subtract(axis.Scale(direction.Dot(axis)));
    }

    [Test]
    public async Task Should_decline_an_open_round_which_consumes_an_end_edge()
    {
        var (body, edge) = CreateRoundPrism(Math.PI / 3, new(0, 0, 1), .8);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, edge, Radius, out var rounded, out _)).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(body.IsManifoldSolid).IsTrue();
    }

    [Test]
    public async Task Should_cut_an_open_round_between_nonparallel_end_faces()
    {
        var (prism, selected) = CreateRoundPrism(Math.PI / 2, new(0, 0, 1), 8);
        const double slope = .2;
        var vertices = prism.Vertices.ToArray();
        for (var i = 0; i < vertices.Length; i++)
        {
            var point = vertices[i].Point;
            if (point.Z > 2)
                vertices[i] = new(point with { Z = 4 + slope * point.X });
        }
        var edges = Array.ConvertAll(prism.Edges.ToArray(), edge => edge with
        {
            Curve = new LineSegment3d(vertices[edge.StartVertex!.Value.Index].Point, vertices[edge.EndVertex!.Value.Index].Point),
            Interval = new(0, 1),
            CurveLabel = null,
        });
        var faces = prism.Faces.ToArray();
        var loops = prism.Loops.ToArray();
        for (var i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            var loopId = face.Loops[0];
            var uses = loops[loopId.Index].Edges.ToArray();
            var corners = Array.ConvertAll(uses, use => Vertex(edges[use.Edge.Index], use.IsReversed));
            var origin = corners[0];
            await Assert.That(Frame3d.TryCreate(origin, corners[1].OffsetFrom(origin), corners[^1].OffsetFrom(origin), out var frame)).IsTrue();
            var domain = Bounds2d.Empty;
            foreach (var corner in corners)
            {
                var uv = frame.ToLocal(corner);
                domain = domain.Include(new Point2d(uv.X, uv.Y));
            }
            loops[loopId.Index] = new(Array.ConvertAll(uses, use =>
            {
                var edge = edges[use.Edge.Index];
                return use with { ParameterCurve = new LineSegment3d(InPlane(Vertex(edge, false)), InPlane(Vertex(edge, true))) };
            }));
            faces[i] = new(new PlanarSurface3d(origin, frame.XAxis, frame.YAxis), domain, [loopId], face.FirstSideIsReversed);

            Point3d InPlane(Point3d point) => frame.ToLocal(point) with { Z = 0 };
        }
        var body = new Brep(vertices, edges, loops, faces, prism.Shells.ToArray(), prism.Regions.ToArray());
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, selected, Radius, out var rounded, out var inserted)).IsTrue();
        var firstMoment = Radius * Radius * Radius * (5d / 6 - Math.PI / 4);
        var sectionArea = Radius * Radius * (1 - Math.PI / 4);
        await Assert.That(body.GetVolume(1e-9) - rounded!.GetVolume(1e-9)).IsEqualTo(4 * sectionArea + slope * firstMoment).Within(1e-7);
        var roundArea = Radius * (2 * Math.PI + slope * Radius * (Math.PI / 2 - 1));
        await Assert.That(rounded.GetFaceArea(inserted, 1e-9)).IsEqualTo(roundArea).Within(1e-7);
        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.02)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);

        Point3d Vertex(BrepEdge edge, bool atEnd) => vertices[(atEnd ? edge.EndVertex : edge.StartVertex)!.Value.Index].Point;
    }

    private static (Brep Body, BrepEdgeId Edge) CreateRoundPrism(double angle, Vector3d axis, double side) =>
        CreateRoundPrism([default, new(side, 0, 0), new(side * Math.Cos(angle), side * Math.Sin(angle), 0)], axis, default);

    private static (Brep Body, BrepEdgeId Edge) CreateRoundPrism(Point3d[] points, Vector3d axis, Point3d corner)
    {
        var corners = points.Select((point, i) => new LineSegment3d(point, points[(i + 1) % points.Length]).ToBSplineCurve()).ToArray();
        var body = BrepPrimitives.CreateLinearSweep(corners, axis, 4);
        var opposite = corner.Along(axis, 4);
        var id = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(edge =>
        {
            var entity = body.GetEdge(edge);
            var a = body.GetVertex(entity.StartVertex!.Value).Point;
            var b = body.GetVertex(entity.EndVertex!.Value).Point;
            return Matches(a, b) || Matches(b, a);
        });
        return (body, id);

        bool Matches(Point3d a, Point3d b) => a.OffsetFrom(corner).Length < 1e-9 && b.OffsetFrom(opposite).Length < 1e-9;
    }
}
