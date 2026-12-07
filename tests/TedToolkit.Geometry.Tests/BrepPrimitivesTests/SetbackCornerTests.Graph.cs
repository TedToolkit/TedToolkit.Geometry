namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("box")]
    [Arguments("permuted")]
    public async Task Should_reconstruct_the_native_planar_g1_fill(string name)
    {
        var native = await ReadFixture();
        var graph = await ReadGraphFixture();
        var faces = ReadBoxFaces();
        if (name == "permuted")
            faces = [faces[2], faces[0], faces[1]];
        var rounds = ReadRounds(native, name);
        var cycle = SetbackCorner.ReadCycle(faces, rounds, 1, 1e-9);
        var boundary = SetbackGraphBoundary.Create(faces, rounds, cycle, 1e-9);
        await CompareAffinelyProjectedPatches(boundary, graph, name);
        var result = SetbackPlanarGraph.Create(boundary, 1e-9);
        await Assert.That(result).IsNotNull();
        await Assert.That(result!.Degree).IsEqualTo((int)graph[$"{name}-graph"][0]);
        await CompareFill(result.Patches, graph, name, Transform3d.Identity, tolerance: 6e-8);
        await CheckGraphSeams(result.Patches, boundary.WorldPlanes);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_fit_the_box_graph_from_selected_brep_edges(bool moved)
    {
        var graph = await ReadGraphFixture();
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var selected = SelectBoxCornerEdges(body, [2, 2, 2], out var vertex);
        var movement = moved
            ? Transform3d.Identity.Rotate(new(1, 2, -1), .65).Translate(new(20, -30, 17))
            : Transform3d.Identity;
        const double tolerance = 1e-9;
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body.Transform(movement), vertex, selected, tolerance,
            out var preparation, [6, 6, 6])).IsTrue();
        var boundary = SetbackGraphBoundary.Create(preparation!.Faces, preparation.Rounds, preparation.Cycle, tolerance);
        await Assert.That(boundary.Origin.OffsetFrom(movement.Origin).Length).IsLessThan(tolerance);
        var fill = SetbackPlanarGraph.Create(boundary, tolerance);
        await Assert.That(fill).IsNotNull();
        await Assert.That(fill!.Degree).IsEqualTo((int)graph["box-graph"][0]);
        await CheckGraphSeams(fill.Patches, boundary.WorldPlanes);

        // The B-rep's first round can start on the opposite support. Match
        // boundary patches by the two rail ends and remap their across charts.
        var matched = new HashSet<int>();
        for (var i = 0; i < 3; i++)
        {
            var native = graph[$"box-graph-{i}"];
            var first = movement.Transform(Vector(native, 0).AsPoint());
            var last = movement.Transform(Vector(native, 27).AsPoint());
            var patch = Enumerable.Range(0, 3).Single(j => MatchesEnds(fill.Patches[j], first, last) || MatchesEnds(fill.Patches[j], last, first));
            await Assert.That(matched.Add(patch)).IsTrue();
            var reverse = fill.Patches[patch].Evaluate(0, 0).OffsetFrom(first).Length > tolerance;
            await ComparePatch(fill.Patches[patch], native, movement, reverse, tolerance: 6e-8);
        }

        static bool MatchesEnds(BSplineSurface candidate, Point3d a, Point3d b) =>
            candidate.Evaluate(0, 0).OffsetFrom(a).Length < tolerance && candidate.Evaluate(0, 1).OffsetFrom(b).Length < tolerance;
    }

    private static async Task CompareAffinelyProjectedPatches(SetbackGraphBoundary boundary,
        IReadOnlyDictionary<string, double[]> native, string name)
    {
        var degree = (int)native[$"{name}-graph"][0];
        var model = SetbackGraphModel.Create(boundary, degree);
        var affine = SetbackAffineSystem.Solve(model.PlaneEquations, model.PlaneOffsets, 1e-9);
        await Assert.That(affine).IsNotNull();
        var particular = affine!.Particular;
        var variables = affine.Evaluate(Enumerable.Repeat(.1, affine.FreeDirections.RowCount).ToArray());
        foreach (var values in new[] { particular, variables })
        {
            var actual = model.PlaneEquations.Multiply(values);
            for (var row = 0; row < actual.Length; row++)
                await Assert.That(actual[row]).IsEqualTo(model.PlaneOffsets[row]).Within(1e-11);
        }

        double[] chart = [0, .25, .6, 1];
        for (var i = 0; i < model.Patches.Length; i++)
        {
            var patch = model.Patches[i].Evaluate(variables, boundary.Axis).ToSurface();
            var row = native[$"{name}-graph-{i}"];
            var index = 0;
            foreach (var u in chart)
            foreach (var v in chart)
            {
                var jet = patch.EvaluateJet(u, v);
                var position = jet.Position.Along(boundary.Origin.OffsetFrom(default), 1).OffsetFrom(Vector(row, index).AsPoint());
                await Assert.That(AlongGraphPlane(position).Length).IsLessThan(1e-9);
                await Assert.That(AlongGraphPlane(jet.DerivativeU.Subtract(Vector(row, index + 3))).Length).IsLessThan(1e-9);
                await Assert.That(AlongGraphPlane(jet.DerivativeV.Subtract(Vector(row, index + 6))).Length).IsLessThan(1e-9);
                index += 9;
            }
        }

        Vector3d AlongGraphPlane(Vector3d v) => v.Subtract(boundary.Axis.Scale(v.Dot(boundary.Axis)));
    }

    private static async Task CompareFill(BSplineSurface[] patches, IReadOnlyDictionary<string, double[]> native,
        string name, Transform3d transform, double tolerance)
    {
        await Assert.That(patches.Length).IsEqualTo(6);
        for (var i = 0; i < patches.Length; i++)
            await ComparePatch(patches[i], native[$"{name}-graph-{i}"], transform, false, tolerance);
    }

    private static async Task CheckGraphSeams(BSplineSurface[] patches, SetbackSupportPlane[] planes)
    {
        var count = planes.Length;
        for (var i = 0; i < count; i++)
        {
            var next = (i + 1) % count;
            var outer = patches[i];
            var inside = patches[count + i];
            var neighbor = patches[count + next];
            foreach (var t in new[] { .15, .35, .65, .85 })
            {
                await CheckJoin(outer.EvaluateJet(1, .5 * t), inside.EvaluateJet(1, 1 - t));
                await CheckJoin(outer.EvaluateJet(1, .5 * (1 + t)), neighbor.EvaluateJet(t, 1));
                await CheckJoin(inside.EvaluateJet(t, 0), neighbor.EvaluateJet(0, t));

                await CheckPlane(outer.EvaluateJet(t, 0), planes[i]);
                await CheckPlane(outer.EvaluateJet(t, 1), planes[next]);
            }
        }

        static async Task CheckJoin(SurfaceDerivatives3d first, SurfaceDerivatives3d second)
        {
            await Assert.That(first.Position.OffsetFrom(second.Position).Length).IsLessThan(2e-9);
            await Assert.That(Math.Abs(Normal(first).Dot(Normal(second)))).IsEqualTo(1d).Within(2e-9);
        }

        static async Task CheckPlane(SurfaceDerivatives3d jet, SetbackSupportPlane plane)
        {
            await Assert.That(Math.Abs(jet.Position.OffsetFrom(plane.Point).Dot(plane.Normal))).IsLessThan(2e-9);
            await Assert.That(Math.Abs(Normal(jet).Dot(plane.Normal))).IsEqualTo(1d).Within(2e-9);
        }

        static Vector3d Normal(SurfaceDerivatives3d jet) =>
            jet.DerivativeU.Cross(jet.DerivativeV).TryNormalizeDirection(out var normal)
                ? normal : throw new InvalidOperationException("The seam has an undefined tangent plane.");
    }

    private static async Task ComparePatch(BSplineSurface patch, double[] native, Transform3d transform, bool reversed, double tolerance)
    {
        double[] chart = [0, .25, .6, 1];
        var index = 0;
        foreach (var u in chart)
        foreach (var v in chart)
        {
            var jet = patch.EvaluateJet(u, reversed ? 1 - v : v);
            var position = transform.Transform(Vector(native, index).AsPoint());
            var du = transform.Transform(Vector(native, index + 3));
            var dv = transform.Transform(Vector(native, index + 6)).Scale(reversed ? -1 : 1);
            await Assert.That(jet.Position.OffsetFrom(position).Length).IsLessThan(tolerance);
            await Assert.That(jet.DerivativeU.Subtract(du).Length).IsLessThan(tolerance);
            await Assert.That(jet.DerivativeV.Subtract(dv).Length).IsLessThan(tolerance);
            index += 9;
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadGraphFixture() =>
        SolidCoreReference.ReadObservations("setback_graph", "TEDTOOLKIT_SETBACK_GRAPH_REFERENCE");

    private static BrepEdgeRound[] SelectBoxCornerEdges(Brep body, ReadOnlySpan<double> radii, out BrepVertexId selectedVertex)
    {
        var vertex = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length).Single(i => body.Vertices[i].Point == default));
        selectedVertex = vertex;
        var selected = new BrepEdgeRound[3];
        for (var axis = 0; axis < selected.Length; axis++)
        {
            var endpoint = default(Point3d).Along(Axes[axis], 16);
            var edge = Enumerable.Range(0, body.Edges.Length).Single(i =>
            {
                var candidate = body.Edges[i];
                return candidate.StartVertex == vertex && body.GetVertex(candidate.EndVertex!.Value).Point == endpoint ||
                       candidate.EndVertex == vertex && body.GetVertex(candidate.StartVertex!.Value).Point == endpoint;
            });
            selected[axis] = new(new(edge), radii[axis]);
        }
        return selected;
    }
}
