using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class VariableRoundAtCylinderTests
{
    private const double Length = 60;
    private const double Width = 40;
    private const double Height = 20;
    private const double CylinderRadius = 5;
    private const double EdgeEnd = Length - CylinderRadius;
    private static double SourceVolume => Length * Width * Height -
        Height * CylinderRadius * CylinderRadius * (1 - Math.PI / 4);

    [Test]
    public async Task Should_match_the_pinned_single_cylinder_source()
    {
        var body = await CreateSource(Frame3d.Identity, Frame3d.Identity);
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();

        var native = await ReadFixture();
        var expected = native["retry-source"];
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(counts.SequenceEqual(expected[..4])).IsTrue();
        var points = body.Vertices.ToArray().Select(vertex => vertex.Point).ToArray();
        foreach (var vertex in ReadVertices(native["retry-source-vertices"]))
            await HasVertex(points, vertex, 1e-8);
        var measures = BrepOperations.Measure(record, 1e-10);
        await Close(measures.SurfaceArea, expected[4], 1e-6);
        await Close(measures.Volume, expected[5], 1e-6);
        await Close(measures.Volume, SourceVolume, 1e-7);
        await CheckMesh(record, native["retry-source-mesh"], measures.Volume);
    }

    [Test]
    [Arguments("retry-forward", 1d, 5d, false)]
    [Arguments("retry-larger-start", 2d, 5d, false)]
    [Arguments("retry-turned", 1d, 5d, false)]
    [Arguments("retry-small", 5d, 1d, false)]
    [Arguments("retry-small-2", 5d, 2d, false)]
    [Arguments("retry-small", 5d, 1d, true)]
    public async Task Should_match_the_pinned_round_into_a_cylinder(string name, double start, double end, bool reflect)
    {
        const double tolerance = 1e-7;
        var frame = Frame3d.Identity;
        if (name == "retry-larger-start")
            await Assert.That(Frame3d.TryCreate(new(18, -7, 4), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var boxFrame = frame;
        if (name == "retry-turned")
            await Assert.That(Frame3d.TryCreate(new(Length, Width, 0), new(-1, 0, 0), new(0, -1, 0), out boxFrame)).IsTrue();
        var source = await CreateSource(boxFrame, frame);
        var pick = frame.ToWorld(new Point3d(EdgeEnd / 2, Width, Height));
        if (reflect)
        {
            source = source.Scale(new(-1, 1, 1));
            pick = pick with { X = -pick.X };
        }
        var selected = PickEdge(source, pick);
        await Assert.That(selected.Index).IsGreaterThanOrEqualTo(0);
        var first = source.GetVertex(source.GetEdge(selected).StartVertex!.Value).Point;
        var oriented = frame.ToLocal(reflect ? first with { X = -first.X } : first).X < EdgeEnd / 2;
        if ((name == "retry-forward" && !oriented) || (name == "retry-turned" && oriented))
        {
            source = ReverseSourceLine(source, selected);
            oriented = !oriented;
        }
        var law = oriented ? new LinearRadiusEdge(selected, start, end) : new(selected, end, start);
        await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(source, [law], out var result, tolerance)).IsTrue();
        await Assert.That(result!.IsManifoldSolid).IsTrue();
        var body = reflect ? result.Scale(new(-1, 1, 1)) : result;
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);

        var native = await ReadFixture();
        var expected = native[name];
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(counts.SequenceEqual(expected[..4])).IsTrue();
        var vertices = body.Vertices.ToArray().Select(vertex => frame.ToLocal(vertex.Point)).ToArray();
        foreach (var vertex in ReadVertices(native[$"{name}-vertices"]))
            await HasVertex(vertices, vertex, 3e-7);
        var slope = (end - start) / EdgeEnd;
        await HasVertex(vertices, new(EdgeEnd, Width, Height - end), 1e-10);
        var extendedRadius = end + slope * CylinderRadius;
        if (extendedRadius >= CylinderRadius)
        {
            await HasVertex(vertices, new(Length, Width - extendedRadius, Height), 3e-7);
            await HasVertex(vertices, new(Length, Width - CylinderRadius,
                Height - CutDepth(extendedRadius, CylinderRadius, slope)), 3e-7);
        }
        else
        {
            var low = 0d;
            var high = Math.PI / 2;
            for (var i = 0; i < 54; i++)
            {
                var middle = (low + high) / 2;
                var (sine, cosine) = Math.SinCos(middle);
                if (CylinderRadius * (1 - cosine) < end + slope * CylinderRadius * sine)
                    low = middle;
                else
                    high = middle;
            }
            var (sin, cos) = Math.SinCos((low + high) / 2);
            await HasVertex(vertices, new(EdgeEnd + CylinderRadius * sin,
                Width - CylinderRadius * (1 - cos), Height), 3e-7);
        }
        await CheckTrimLifts(body, frame, start, slope, tolerance);
        var measures = BrepOperations.Measure(record, 1e-9);
        await Close(measures.SurfaceArea, expected[4], .002);
        await Close(measures.Volume, expected[5], 2e-5);
        await Close(measures.Volume, SourceVolume - RemovedVolume(start, end), 2e-5);
        if (name == "retry-turned")
            await Close(measures.Volume, native["retry-forward"][5], 2e-5);

        await CheckMesh(record, native[$"{name}-mesh"], measures.Volume);

        var exchange = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: tolerance)]);
        var data = StepPart21.Parse(exchange.Text);
        var representation = data.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var restored = new StepGeometryReader(data, context).ReadSolid(exchange.Bodies.Single().Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(restored, validateTopology: true).IsManifoldSolid).IsTrue();
        await Close(BrepOperations.Measure(restored, 1e-9).Volume, measures.Volume, 2e-5);
    }

    [Test]
    public async Task Should_share_one_vertex_where_the_top_rail_reaches_the_end_plane()
    {
        const double tolerance = 1e-7;
        var source = await CreateSource(Frame3d.Identity, Frame3d.Identity);
        var id = PickEdge(source, new(EdgeEnd / 2, Width, Height));
        var forward = source.GetVertex(source.GetEdge(id).StartVertex!.Value).Point.X < EdgeEnd / 2;
        var law = forward ? new LinearRadiusEdge(id, 2, 4.75) : new(id, 4.75, 2);
        await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(source, [law], out var rounded, tolerance)).IsTrue();
        var body = rounded!;
        await Assert.That((body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.IsManifoldSolid)).IsEqualTo((11, 17, 8, true));
        await HasVertex(body.Vertices.ToArray().Select(vertex => vertex.Point).ToArray(), new(Length, Width - CylinderRadius, Height), 1e-10);
        await CheckTrimLifts(body, Frame3d.Identity, 2, .05, tolerance);
        BrepConverter.ToRecord(body).ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static async Task<Brep> CreateSource(Frame3d boxFrame, Frame3d comparisonFrame)
    {
        var box = BrepPrimitives.CreateBox(boxFrame, Length, Width, Height);
        var corner = comparisonFrame.ToWorld(new Point3d(Length, Width, Height / 2));
        var id = PickEdge(box, corner);
        await Assert.That(id.Index).IsGreaterThanOrEqualTo(0);
        await Assert.That(ExactRoundBuilder.TryRoundEdges(box, [id], CylinderRadius, out var source)).IsTrue();
        return source!;
    }

    private static BrepEdgeId PickEdge(Brep body, Point3d point) => new(Array.FindIndex(body.Edges.ToArray(), edge =>
        edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(point).Length < 1e-8));

    private static Brep ReverseSourceLine(Brep body, BrepEdgeId id)
    {
        var edges = body.Edges.ToArray();
        var edge = edges[id.Index];
        var start = edge.EndVertex!.Value;
        var end = edge.StartVertex!.Value;
        edges[id.Index] = edge with { StartVertex = start, EndVertex = end,
            Curve = new LineSegment3d(body.GetVertex(start).Point, body.GetVertex(end).Point), Interval = new(0, 1) };
        var loops = Array.ConvertAll(body.Loops.ToArray(), loop => new BrepLoop(Array.ConvertAll(loop.Edges.ToArray(), use =>
            use.Edge != id ? use : use with { IsReversed = !use.IsReversed, ParameterCurve = new LineSegment3d(
                use.ParameterCurve.Evaluate(edge.Interval.Max), use.ParameterCurve.Evaluate(edge.Interval.Min)) })));
        return new(body.Vertices.ToArray(), edges, loops, body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray());
    }

    private static async Task CheckMesh(BrepRecord record, double[] native, double volume)
    {
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measured.OpenEdges, measured.InvalidEdges, measured.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(native[2..5].SequenceEqual([0d, 0d, 2d])).IsTrue();
        await Close(measured.Area, native[5], 1);
        await Close(measured.Volume, native[6], 3);
        await Close(measured.Volume, volume, 3);
    }

    private static async Task CheckTrimLifts(Brep body, Frame3d frame, double start, double slope, double tolerance)
    {
        var incidence = new Dictionary<BrepEdgeId, List<(BrepFace Face, BrepEdgeUse Use)>>();
        foreach (var face in body.Faces.ToArray())
        foreach (var use in body.Loops[face.Loops[0].Index].Edges.ToArray())
        {
            if (!incidence.TryGetValue(use.Edge, out var uses))
                incidence.Add(use.Edge, uses = []);
            uses.Add((face, use));
        }
        var junctions = 0;
        foreach (var (id, uses) in incidence)
        {
            await Assert.That(uses.Count).IsEqualTo(2);
            await Assert.That(uses[0].Use.IsReversed).IsNotEqualTo(uses[1].Use.IsReversed);
            var shared = uses.All(use => use.Face.SurfaceLabel is ConeFaceLabel or CylinderFaceLabel);
            if (shared)
                junctions++;
            var edge = body.GetEdge(id);
            foreach (var fraction in new[] { .11, .28, .53, .77, .93 })
            {
                var parameter = edge.Interval.Evaluate(fraction);
                var point = edge.Curve.Evaluate(parameter);
                foreach (var (face, use) in uses)
                {
                    var uv = use.ParameterCurve.Evaluate(parameter);
                    var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                    await Close(lifted.OffsetFrom(point).Length, 0, tolerance);
                }
                if (shared)
                {
                    var local = frame.ToLocal(point);
                    var x = local.X - EdgeEnd;
                    var y = local.Y - (Width - CylinderRadius);
                    await Close(double.Hypot(x, y), CylinderRadius, tolerance);
                    // Evaluate the independent depth at the same azimuth on the exact cylinder.
                    // Taking sqrt of the off-cylinder inset is ill-conditioned near the side rail.
                    var (sin, cos) = Math.SinCos(Math.Atan2(x, y));
                    var station = EdgeEnd + CylinderRadius * sin;
                    var inset = CylinderRadius * (1 - cos);
                    await Close(local.Z, Height - CutDepth(start + slope * station, inset, slope), tolerance);
                }
            }
        }
        await Assert.That(junctions).IsEqualTo(1);
    }

    private static double RemovedVolume(double start, double end)
    {
        var slope = (end - start) / EdgeEnd;
        var beforeCylinder = Section(1, 0) * EdgeEnd * (start * start + start * end + end * end) / 3;
        var inCylinder = 0d;
        // Integrate the cut of the new round only on points inside the pre-rounded solid.
        // The angle charts the cylindrical footprint, including at its vertical tangent.
        const int cells = 64;
        var step = Math.PI / (2 * cells);
        var nodes = GaussLegendreRule.GetNodes(16);
        for (var cell = 0; cell < cells; cell++)
        foreach (var node in nodes)
        {
            var sample = node.MapTo(cell * step, (cell + 1) * step);
            var (sine, cosine) = Math.SinCos(sample.Location);
            var radius = end + slope * CylinderRadius * sine;
            var inset = CylinderRadius * (1 - cosine);
            if (radius > inset)
                inCylinder += Section(radius, inset) * CylinderRadius * cosine * sample.Weight;
        }
        return beforeCylinder + inCylinder;

        double Section(double radius, double from)
        {
            // Integrate in square-root inset to resolve the depth near the side contact.
            var section = 0d;
            foreach (var node in GaussLegendreRule.GetNodes(24))
            {
                var sample = node.MapTo(Math.Sqrt(from), Math.Sqrt(radius));
                section += CutDepth(radius, sample.Location * sample.Location, slope) * 2 * sample.Location * sample.Weight;
            }
            return section;
        }
    }

    private static double CutDepth(double radius, double inset, double slope)
    {
        var remaining = radius - inset;
        var diagonal = Math.Sqrt(2 * (1 + slope * slope) * inset);
        var root = 2 * remaining / (diagonal + Math.Sqrt(diagonal * diagonal + 4 * remaining));
        return root * root;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadFixture() =>
        SolidCoreReference.ReadObservations("variable_edge_junctions", "TEDTOOLKIT_VARIABLE_EDGE_JUNCTIONS_SOLIDCORE_REFERENCE");

    private static Point3d[] ReadVertices(double[] values) => Array.ConvertAll(values.Chunk(3).ToArray(),
        coordinates => new Point3d(coordinates[0], coordinates[1], coordinates[2]));

    private static Task HasVertex(Point3d[] points, Point3d expected, double tolerance) =>
        Close(points.Min(point => point.OffsetFrom(expected).Length), 0, tolerance);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
