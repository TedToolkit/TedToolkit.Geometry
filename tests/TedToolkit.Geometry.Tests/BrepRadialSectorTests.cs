namespace TedToolkit.Geometry.Tests;

internal sealed class BrepEdgeUseStepOffTests
{
    private static readonly BrepFaceUse Front = new(new(0), false);

    [Test]
    [Arguments("zero", 0d)]
    [Arguments("planar", .4)]
    [Arguments("custom-plane", .3)]
    [Arguments("outside", 4d)]
    [Arguments("fallback", .4)]
    public async Task Should_preserve_the_native_frame_on_planar_steps_and_unresolved_sections(string name, double distance)
    {
        var body = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 4, 3));
        var edge = body.GetEdge(new(0));
        var use = body.GetRadialEdgeUses(new(0))[0];
        Point3d? center = name switch { "custom-plane" => new(1.05, .15, 0), "fallback" => new(1, 0, 2), _ => null };
        Vector3d? normal = name == "custom-plane" ? new(1, 1, 0) : null;
        var row = (await CurvatureSampleReference.Read())[$"edge-binormal-step-{name}"];

        var found = body.TryGetEdgeUseBinormalStepOff(use, edge.Interval.Evaluate(.25), Front, distance, out var result, center, normal);

        await Assert.That(found).IsEqualTo(row[0] == 1);
        await Assert.That(result.Point.OffsetFrom(new(row[1], row[2], row[3])).Length).IsLessThan(1e-9);
        await Assert.That(result.Tangent.TryNormalizeDirection(out var direction)).IsTrue();
        await Assert.That(direction.Subtract(new(row[4] / 4, row[5] / 4, row[6] / 4)).Length).IsLessThan(1e-12);
        await Assert.That(result.FaceNormal.Subtract(new(row[7], row[8], row[9])).Length).IsLessThan(1e-12);
        var stepped = found && distance > 0;
        var nativeScale = stepped ? result.Tangent.Length / 4 : 1;
        await Assert.That(result.Binormal.Subtract(new(row[10] * nativeScale, row[11] * nativeScale, row[12] * nativeScale)).Length)
            .IsLessThan(1e-12);
        await Assert.That(result.SurfaceParameters.DistanceTo(new(row[13], row[14]))).IsLessThan(1e-9);
        if (name == "custom-plane")
        {
            var offset = result.Point.OffsetFrom(center!.Value);
            await Assert.That(offset.Length).IsEqualTo(distance).Within(1e-9);
            await Assert.That(offset.Dot(normal!.Value)).IsEqualTo(0).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_step_into_both_charts_of_a_spherical_seam()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var edge = sphere.GetEdge(new(0));
        var parameter = edge.Interval.Evaluate(.5);
        var reference = await CurvatureSampleReference.Read();
        var samples = new List<BrepEdgeUseBinormal>();
        foreach (var use in sphere.GetRadialEdgeUses(new(0)).ToArray())
        {
            await Assert.That(sphere.TryGetEdgeUseBinormalStepOff(use, parameter, Front, .2, out var step)).IsTrue();
            samples.Add(step);
        }

        var ordered = samples.OrderBy(sample => sample.SurfaceParameters.X).ToArray();
        await Assert.That(ordered.Length).IsEqualTo(2);
        for (var i = 0; i < ordered.Length; i++)
        {
            var step = ordered[i];
            var row = reference[$"edge-binormal-step-sphere-{i}"];
            await Assert.That(step.Point.OffsetFrom(new(row[1], row[2], row[3])).Length).IsLessThan(1e-7);
            await Assert.That(step.FaceNormal.Subtract(new(row[7], row[8], row[9])).Length).IsLessThan(1e-7);
            await Assert.That(step.Binormal).IsEqualTo(step.FaceNormal.Cross(step.Tangent));
            await Assert.That(step.Binormal.TryNormalizeDirection(out var direction)).IsTrue();
            var native = new Vector3d(row[10], row[11], row[12]);
            await Assert.That(direction.Subtract(native.Divide(native.Length)).Length).IsLessThan(1e-7);
            var delta = step.Point.OffsetFrom(edge.Curve.Evaluate(parameter));
            await Assert.That(delta.Length).IsEqualTo(.2).Within(1e-8);
            await Assert.That(delta.Dot(step.Tangent)).IsEqualTo(0).Within(1e-8);
        }
    }
}

internal sealed class BrepRadialSectorTests
{
    [Test]
    [Arguments("box", .5, false, 0d)]
    [Arguments("box-step", .5, true, .01)]
    [Arguments("box-failed-step", .5, true, 1d)]
    [Arguments("l-inner", .5, false, 0d)]
    [Arguments("l-outer", .5, false, 0d)]
    [Arguments("kink-narrow", .2, false, 0d)]
    [Arguments("kink-wide", .5, false, 0d)]
    [Arguments("cylinder-seam", .5, false, 0d)]
    [Arguments("lamina", 0d, false, 0d)]
    public async Task Should_match_the_native_radial_sector_decisions(string name, double degrees, bool stepOff, double edgeTolerance)
    {
        var (body, point) = Fixture(name);
        var edge = body.ClosestEdgeTo(point)!.Value.Edge!.Value;
        if (stepOff)
        {
            var edges = body.Edges.ToArray();
            edges[edge.Index] = edges[edge.Index] with { Tolerance = edgeTolerance };
            body = new(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(),
                body.Regions.ToArray());
        }

        var uses = body.GetRadialEdgeUses(edge).ToArray();
        var materialSides = body.Regions.ToArray().Where(region => !region.IsVoid).SelectMany(region => region.Shells.ToArray())
            .SelectMany(shell => body.GetShell(shell).Faces.ToArray()).ToArray();
        var reference = await CurvatureSampleReference.Read();
        var row = reference[$"edge-radial-sector-{name}"];
        var angleRow = reference[$"edge-sector-angle-{name}"];
        var angle = degrees * (Math.PI / 180);
        var parameter = body.GetEdge(edge).Interval.Evaluate(.37);

        await Assert.That(uses.Length).IsEqualTo(name == "lamina" ? 1 : 2);
        foreach (var use in uses)
        {
            var side = name == "lamina" ? new BrepFaceUse(use.Face, false) : materialSides.Single(side => side.Face == use.Face);
            await Assert.That(Encode(body.IsRadialSectorTangent(use, side, angle))).IsEqualTo(row[0]);
            await Assert.That(Encode(body.IsRadialSectorTangent(use, side, angle, coincidenceTest: true))).IsEqualTo(row[1]);
            await Assert.That(Encode(body.IsRadialSectorConvex(use, side, 3, angle, stepOff))).IsEqualTo(row[2]);
            await Assert.That(body.TryGetRadialSectorAngle(use, side, parameter, out var materialAngle)).IsTrue();
            await Assert.That(materialAngle).IsEqualTo(angleRow[0]).Within(1e-9);
            await Assert.That(body.TryGetRadialSectorAngle(use, side with { IsReversed = !side.IsReversed }, parameter, out var otherAngle)).IsTrue();
            await Assert.That(otherAngle).IsEqualTo(angleRow[1]).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_select_the_adjacent_wedge_using_the_face_side()
    {
        var body = JoinedSheets([new(0, 1, 0), new(0, 0, 1), new(0, -1, 0)]);
        var use = body.GetRadialEdgeUses(new(0)).ToArray().Single(use => use.Face.Index == 0);

        await Assert.That(body.IsRadialSectorTangent(use, new(use.Face, false), .01) is true).IsTrue();
        await Assert.That(body.IsRadialSectorTangent(use, new(use.Face, true), .01) is false).IsTrue();
        await Assert.That(body.TryGetRadialSectorAngle(use, new(use.Face, false), .5, out var straight)).IsTrue();
        await Assert.That(straight).IsEqualTo(Math.PI).Within(1e-12);
        await Assert.That(body.TryGetRadialSectorAngle(use, new(use.Face, true), .5, out var other)).IsTrue();
        await Assert.That(other).IsEqualTo(3 * Math.PI / 2).Within(1e-12);
    }

    [Test]
    public async Task Should_require_inward_directions_with_the_same_sense_for_coincidence()
    {
        var body = JoinedSheets([new(0, 1, 0), new(0, 1, 0)]);
        var use = body.GetRadialEdgeUses(new(0))[0];
        var side = new BrepFaceUse(use.Face, false);

        await Assert.That(body.IsRadialSectorTangent(use, side, .01) is false).IsTrue();
        await Assert.That(body.IsRadialSectorTangent(use, side, .01, coincidenceTest: true) is true).IsTrue();
    }

    private static double Encode(bool? value) => value is { } decision ? decision ? 1 : 0 : -1;

    private static (Brep Body, Point3d EdgePoint) Fixture(string name) => name switch
    {
        "l-inner" or "l-outer" => (Prism([new(0, 0), new(10, 0), new(10, 4), new(4, 4), new(4, 10), new(0, 10)]),
            name == "l-inner" ? new(4, 4, 2.5) : new(10, 0, 2.5)),
        "kink-narrow" or "kink-wide" => (Prism([new(0, 0), new(10, 0), new(20, 10 * Math.Tan(Math.PI / 600)), new(20, 12), new(0, 12)]),
            new(10, 0, 2.5)),
        "cylinder-seam" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 7), new(3, 0, 3.5)),
        "lamina" => (BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 3), new(1, 0, 0)),
        _ => (BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4), new(5, 0, 4)),
    };

    private static Brep Prism(Point2d[] points) =>
        BrepPrimitives.CreateLinearSweep(points.Select((a, i) =>
        {
            var b = points[(i + 1) % points.Length];
            return new LineSegment3d(new(a.X, a.Y, 0), new(b.X, b.Y, 0)).ToBSplineCurve();
        }).ToArray(), new(0, 0, 1), 5);

    internal static Brep JoinedSheets(Vector3d[] inwardDirections)
    {
        var vertices = new List<BrepVertex> { new(default), new(new(1, 0, 0)) };
        var edges = new List<BrepEdge> { new(new LineSegment3d(default, new(1, 0, 0)), new(0, 1), new(0), new(1)) };
        var loops = new List<BrepLoop>();
        var faces = new List<BrepFace>();
        foreach (var inward in inwardDirections)
        {
            var sheet = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), inward), new(0, 0, 1, 1));
            int[] vertexIds = [0, 1, vertices.Count, vertices.Count + 1];
            vertices.AddRange(sheet.Vertices[2..].ToArray());
            var uses = sheet.Loops[0].Edges.ToArray();
            for (var i = 1; i < uses.Length; i++)
            {
                uses[i] = uses[i] with { Edge = new(edges.Count) };
                edges.Add(sheet.Edges[i] with { StartVertex = new(vertexIds[i]), EndVertex = new(vertexIds[(i + 1) % uses.Length]) });
            }
            faces.Add(sheet.Faces[0].WithLoops([new(loops.Count)]));
            loops.Add(new(uses));
        }

        var sides = Enumerable.Range(0, faces.Count).SelectMany(i => new BrepFaceUse[] { new(new(i), false), new(new(i), true) });
        return new([.. vertices], [.. edges], [.. loops], [.. faces], [new(new(0), [.. sides])], [new(true, [new(0)])]);
    }
}
