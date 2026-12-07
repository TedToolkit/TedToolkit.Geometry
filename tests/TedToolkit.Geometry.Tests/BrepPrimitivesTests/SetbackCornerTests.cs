using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    private static readonly Vector3d[] Axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];

    [Test]
    [Arguments("box")]
    [Arguments("skew")]
    [Arguments("four")]
    public async Task Should_calculate_native_minimum_and_default_setbacks(string name)
    {
        var native = await ReadFixture();
        SetbackFace[] faces;
        SetbackEdge[] edges;
        switch (name)
        {
            case "box":
                faces = ReadBoxFaces();
                edges = ReadBoxEdges();
                break;
            case "skew":
                Vector3d[] skew = [Axes[0], new(.5, Math.Sqrt(.75), 0), new(0, .6, .8)];
                faces = [.. Enumerable.Range(0, 3).Select(i => Face(default, skew[(i + 2) % 3].Cross(skew[(i + 1) % 3])))];
                edges = [.. Enumerable.Range(0, 3).Select(i => new SetbackEdge(skew[i], i + 1, (i + 1) % 3, (i + 2) % 3))];
                break;
            default:
                Vector3d[] four = [new(1, 0, 1), new(0, 1, 1), new(-1, 0, 1), new(0, -1, 1)];
                double[] radii = [1, 1.5, 2, 1.25];
                faces = [.. Enumerable.Range(0, 4).Select(i => Face(default, four[(i + 1) % 4].Cross(four[i])))];
                edges = [.. Enumerable.Range(0, 4).Select(i => new SetbackEdge(four[i], radii[i], (i + 3) % 4, i))];
                break;
        }

        var result = SetbackCorner.GetDistances(faces, edges);
        var row = native[$"{name}-distances"];
        var move = Transform3d.Identity.Rotate(new(1, -2, 3), .84);
        var moved = SetbackCorner.GetDistances(
            faces.Select(face => Face(default, move.Transform(face.OutwardNormal))).ToArray(),
            edges.Reverse().Select(edge => edge with { Away = move.Transform(edge.Away), Radius = edge.Radius * 4 }).ToArray());
        for (var i = 0; i < edges.Length; i++)
        {
            await Assert.That(result[i].Minimum).IsEqualTo(row[2 * i]).Within(2e-13);
            await Assert.That(result[i].Default).IsEqualTo(row[2 * i + 1]).Within(2e-13);
            await Assert.That(moved[^(i + 1)].Minimum).IsEqualTo(4 * result[i].Minimum).Within(2e-13);
            await Assert.That(moved[^(i + 1)].Default).IsEqualTo(4 * result[i].Default).Within(2e-13);
        }
    }

    [Test]
    [Arguments("zero-radius", "positive radius")]
    [Arguments("missing-edge", "exactly two")]
    [Arguments("same-line", "one line")]
    public async Task Should_refuse_invalid_setback_distances(string key, string reason)
    {
        var native = await ReadFixture();
        var faces = ReadBoxFaces();
        var edges = ReadBoxEdges();
        if (key == "zero-radius")
            edges[0] = edges[0] with { Radius = 0 };
        else if (key == "missing-edge")
            edges = edges[..2];
        else
            edges[0] = edges[0] with { Away = Axes[1].Scale(-1) };

        await Assert.That(native[key][0]).IsEqualTo(0d);
        await Assert.That(() => SetbackCorner.GetDistances(faces, edges)).Throws<ArgumentException>().WithMessageMatching($"*{reason}*");
    }

    [Test]
    [Arguments("plane")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    [Arguments("sphere-outside")]
    public async Task Should_read_native_signed_heights_and_face_normals(string name)
    {
        var native = await ReadFixture();
        var origin = new Point3d(1, -2, 3);
        var frame = Frame3d.Identity.Translate(origin.OffsetFrom(default));
        var face = name switch
        {
            "plane" => Face(origin, Axes[0]),
            "cylinder" => new SetbackFace(new CylinderSurface3d(frame, 4), Axes[0]),
            "cone" => new SetbackFace(new ConeSurface3d(frame, 4, Math.Atan(.75)), Axes[0]),
            _ => new SetbackFace(new SphereSurface3d(frame, 4), Axes[0], materialInside: false),
        };
        Point3d[] points = [origin, origin.Along(new(3, 4, 5), 1), origin.Along(new(2, 0, -1), 1)];
        var row = native[$"{name}-height"];
        for (var i = 0; i < points.Length; i++)
        {
            var (distance, normal) = face.GetSignedDistance(points[i]);
            await Assert.That(distance).IsEqualTo(row[4 * i]).Within(2e-14);
            await Assert.That(normal.Subtract(Vector(row, 4 * i + 1)).Length).IsLessThan(2e-14);
        }
    }

    [Test]
    [Arguments("box", 1)]
    [Arguments("permuted", 1)]
    [Arguments("g2", 2)]
    public async Task Should_order_the_native_rounds_and_prepare_their_end_sections(string name, int order)
    {
        var native = await ReadFixture();
        var faces = ReadBoxFaces();
        var rounds = ReadRounds(native, name);
        if (name == "permuted")
        {
            faces = [faces[2], faces[0], faces[1]];
            // The same rails may run along either parameter axis.
            rounds[0] = rounds[0] with { Surface = rounds[0].Surface.SwapUV(), Along = SurfaceParameterAxis.V };
        }

        var cycle = SetbackCorner.ReadCycle(faces, rounds, order, 1e-9);
        var mapping = native[$"{name}-cycle"];
        for (var i = 0; i < cycle.Length; i++)
        {
            var side = cycle[i];
            await Assert.That(side.RoundIndex).IsEqualTo((int)mapping[3 * i]);
            await Assert.That(side.FaceIndex).IsEqualTo((int)mapping[3 * i + 1]);
            await Assert.That(side.Reversed).IsEqualTo(mapping[3 * i + 2] != 0);
            var section = side.Section;
            await Assert.That(section.Second is not null).IsEqualTo(order == 2);
            await Assert.That(section.Position.ControlPoints[0].Weight).IsEqualTo(1d).Within(1e-14);
            await Assert.That(section.Position.ControlPoints[^1].Weight).IsEqualTo(1d).Within(1e-14);
            var samples = native[$"{name}-boundary-{i}"];
            for (var j = 0; j <= 8; j++)
            {
                var t = side.Reversed ? 1 - j / 8d : j / 8d;
                var (p, tangent) = section.Position.EvaluateWithDerivative(t);
                var first = section.First.EvaluateHomogeneousJet(t).Point;
                var weight = section.Position.EvaluateHomogeneousJet(t).Point.Weight;
                var rate = first.Numerator.Subtract(p.OffsetFrom(default).Scale(first.Weight)).Divide(weight);
                var offset = 12 * j;
                var along = Vector(samples, offset + 3);
                var across = Vector(samples, offset + 6);
                var direction = rounds[side.RoundIndex].CornerAbove ? 1 : -1;
                await Assert.That(p.OffsetFrom(Vector(samples, offset).AsPoint()).Length).IsLessThan(2e-12);
                await Assert.That(tangent.Scale(side.Reversed ? -1 : 1).Subtract(across).Length).IsLessThan(2e-11);
                await Assert.That(rate.Scale(direction).Cross(along).Length).IsLessThan(2e-11);
                await Assert.That(rate.Scale(direction).Dot(along)).IsGreaterThan(0);
                await Assert.That(rate.Length).IsEqualTo(1d).Within(2e-12);
                if (section.Second is { } second)
                {
                    var jet = second.EvaluateHomogeneousJet(t).Point;
                    var acceleration = jet.Numerator.Subtract(p.OffsetFrom(default).Scale(jet.Weight))
                        .Subtract(rate.Scale(2 * first.Weight)).Divide(weight);
                    var normal = along.Cross(across);
                    await Assert.That(normal.TryNormalizeDirection(out var unit)).IsTrue();
                    var expected = Vector(samples, offset + 9).Dot(unit);
                    await Assert.That(acceleration.Dot(unit) * along.LengthSquared).IsEqualTo(expected).Within(3e-10);
                }
            }
        }
    }

    [Test]
    [Arguments("off-face", "none of the faces")]
    [Arguments("ambiguous-face", "two of the faces")]
    [Arguments("open-cycle", "more than two")]
    [Arguments("wrong-end", "outside its rails")]
    public async Task Should_refuse_native_invalid_end_sections_and_cycles(string key, string reason)
    {
        var native = await ReadFixture();
        var faces = ReadBoxFaces();
        var round = ReadRounds(native, "box")[0];
        SetbackRound[] rounds = [round, round, round];
        if (key == "off-face")
            faces[1] = Face(new(0, -1, 0), Axes[1].Scale(-1));
        else if (key == "ambiguous-face")
            faces[0] = faces[1];
        else if (key == "wrong-end")
            rounds[0] = round with { CornerAbove = true };

        await Assert.That(native[key][0]).IsEqualTo(0d);
        await Assert.That(() => SetbackCorner.ReadCycle(faces, rounds, 1, 1e-9)).Throws<ArgumentException>().WithMessageMatching($"*{reason}*");
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_take_the_end_section_derivative_from_the_retained_span(bool cornerAbove)
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 0, 1), new(2, 0, 0), new(2, 0, 1), new(2, 3, 0), new(2, 3, 1)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var section = SetbackCorner.ReadEndSection(new(surface, SurfaceParameterAxis.U, .5 + 5e-14, cornerAbove), 2);
        await Assert.That(section.Position.Evaluate(.25)).IsEqualTo(new Point3d(2, 0, .25));
        await Assert.That(section.First.EvaluateHomogeneousJet(.25).Point.Numerator).IsEqualTo(cornerAbove ? Axes[0] : Axes[1]);
        await Assert.That(section.Second!.EvaluateHomogeneousJet(.25).Point).IsEqualTo(default(HomogeneousPoint3d));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prepare_setback_rounds_from_a_box_vertex(bool moved)
    {
        var native = await ReadFixture();
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 16, 16, 16);
        var vertex = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length).Single(i => body.Vertices[i].Point == default));
        BrepEdgeRound[] selection = [.. Axes.Select(axis => new BrepEdgeRound(FindEdge(axis), 2))];
        var transform = moved
            ? Transform3d.Identity.Rotate(new(1, 2, -1), .65).Translate(new(20, -30, 17))
            : Transform3d.Identity;
        body = body.Transform(transform);
        const double tolerance = 1e-9;
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selection, tolerance,
            out var preparation, [6d, 6d, 6d])).IsTrue();
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selection, tolerance,
            out var defaults)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selection, tolerance,
            out _, [2d, 6d, 6d])).IsFalse();
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex, selection, tolerance,
            out _, [16d, 6d, 6d])).IsFalse();
        await Assert.That(ExactRoundBuilder.TryPrepareSetback(body, vertex,
            [selection[0], selection[1], selection[1]], tolerance, out _)).IsFalse();
        await Assert.That(preparation!.Faces.Length).IsEqualTo(3);
        for (var i = 0; i < selection.Length; i++)
        {
            var row = native["box-distances"];
            await Assert.That(preparation.Distances[i].Minimum).IsEqualTo(row[2 * i]).Within(tolerance);
            await Assert.That(defaults!.Distances[i].Default).IsEqualTo(row[2 * i + 1]).Within(tolerance);
            var onDefault = defaults.Cycle.Single(side => side.RoundIndex == i).Section.Position.Evaluate(0);
            await Assert.That(onDefault.OffsetFrom(transform.Transform(default(Point3d))).Dot(transform.Transform(Axes[i])))
                .IsEqualTo(row[2 * i + 1]).Within(tolerance);

            var actual = preparation.Cycle.Single(side => side.RoundIndex == i).Section.Position;
            var reference = native[$"executive-section-{i}"];
            var opposite = actual.Evaluate(0).OffsetFrom(transform.Transform(Vector(reference, 24).AsPoint())).Length <= tolerance;
            for (var j = 0; j <= 8; j++)
            {
                var t = j / 8d;
                var point = transform.Transform(Vector(reference, 3 * j).AsPoint());
                await Assert.That(actual.Evaluate(opposite ? 1 - t : t).OffsetFrom(point).Length).IsLessThan(tolerance);
            }
        }

        for (var i = 0; i < preparation.Cycle.Length; i++)
        {
            var face = preparation.Faces[preparation.Cycle[i].FaceIndex];
            var axis = Enumerable.Range(0, 3).Single(j => face.OutwardNormal.Dot(transform.Transform(Axes[j])) < -.99);
            var spring = preparation.Springs[i];
            var p = native[$"spring-executive-{axis}-p-curve"];
            var q = native[$"spring-executive-{axis}-q-curve"];
            var same = spring.FromFirst.Curve.Evaluate(0).OffsetFrom(transform.Transform(Vector(p, 0).AsPoint())).Length < tolerance;
            await CheckNet(spring.FromFirst.Curve, same ? p : q, transform);
            await CheckNet(spring.FromSecond.Curve, same ? q : p, transform);
        }

        BrepEdgeId FindEdge(Vector3d axis)
        {
            var other = default(Point3d).Along(axis, 16);
            for (var i = 0; i < body.Edges.Length; i++)
            {
                var edge = body.Edges[i];
                if (edge.StartVertex == vertex && body.GetVertex(edge.EndVertex!.Value).Point == other ||
                    edge.EndVertex == vertex && body.GetVertex(edge.StartVertex!.Value).Point == other)
                    return new(i);
            }
            throw new InvalidOperationException("The box does not contain the expected edge.");
        }
    }

    private static SetbackFace[] ReadBoxFaces() => [.. Axes.Select(axis => Face(default, axis.Scale(-1)))];

    private static SetbackEdge[] ReadBoxEdges() =>
        [.. Enumerable.Range(0, 3).Select(i => new SetbackEdge(Axes[i], 2, (i + 1) % 3, (i + 2) % 3))];

    private static SetbackFace Face(Point3d origin, Vector3d normal)
    {
        var u = normal.Cross(Math.Abs(normal.Z) > .5 * normal.Length ? Axes[0] : Axes[2]);
        return new(new PlanarSurface3d(origin, u, normal.Cross(u)), normal);
    }

    private static SetbackRound[] ReadRounds(IReadOnlyDictionary<string, double[]> rows, string name) =>
        [.. Enumerable.Range(0, 3).Select(i =>
        {
            var top = name == "permuted" && i == 1;
            return new SetbackRound(ReadRound(rows[$"{name}-input-{i}"]), SurfaceParameterAxis.U, top ? 16 : 6, top);
        })];

    private static Task<IReadOnlyDictionary<string, double[]>> ReadFixture() =>
        SolidCoreReference.ReadObservations("setback_corner", "TEDTOOLKIT_SETBACK_CORNER_REFERENCE");

    private static Vector3d Vector(double[] values, int start) => new(values[start], values[start + 1], values[start + 2]);
}
