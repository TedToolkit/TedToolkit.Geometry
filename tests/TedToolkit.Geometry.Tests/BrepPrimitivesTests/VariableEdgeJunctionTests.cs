using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class VariableEdgeJunctionTests
{
    private readonly record struct Side(Point3d Midpoint, bool AlongY, bool Upper);

    private static readonly Side[] Sides =
    [
        new(new(10, 5, 10), true, true),
        new(new(5, 10, 10), false, true),
        new(new(0, 5, 10), true, false),
        new(new(5, 0, 10), false, false)
    ];

    [Test]
    [Arguments("wr300-two", 2, 0d, 0d)]
    [Arguments("wr300-four", 4, 0d, 0d)]
    [Arguments("slanted", 2, 15d, 15d)]
    [Arguments("slanted-asymmetric", 2, 12d, 19d)]
    public async Task Should_match_wr300_at_the_actual_law_radius_and_keep_a_closed_body(string name, int count,
        double xInclination, double yInclination)
    {
        const double tolerance = 1e-7;
        var slanted = xInclination != 0 || yInclination != 0;
        var xAngle = xInclination * Math.PI / 180;
        var yAngle = yInclination * Math.PI / 180;
        var frame = Frame3d.Identity;
        if (count == 4 || slanted)
            await Assert.That(Frame3d.TryCreate(new(-4, 8, 3), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var box = slanted ? CreateSlantedSource(frame, xAngle, yAngle) : BrepPrimitives.CreateBox(frame, 10, 10, 10);
        var laws = Sides.Take(count).Select(side => FindLaw(box, frame, side)).ToArray();
        await Assert.That(laws.All(law => law.Edge.Index >= 0)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(box, laws, out var rounded, tolerance)).IsTrue();
        var body = rounded!;
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();

        var rust = await SolidCoreReference.ReadObservations("variable_edge_junctions", "TEDTOOLKIT_VARIABLE_EDGE_JUNCTIONS_SOLIDCORE_REFERENCE");
        var native = rust[name];
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(counts.SequenceEqual(native[..4])).IsTrue();
        var vertices = body.Vertices.ToArray();
        if (slanted)
        {
            var xScale = (1 + Math.Sin(xAngle)) / Math.Cos(xAngle);
            var yScale = (1 + Math.Sin(yAngle)) / Math.Cos(yAngle);
            var railX = (10 - xScale * (.5 + .15 * (10 - .5 * yScale))) / (1 - .15 * .15 * xScale * yScale);
            var railY = 10 - yScale * (.5 + .15 * railX);
            await HasVertex(new(railX, railY, 10), 1e-9);
            if (xInclination == yInclination)
            {
                var factor = Math.Tan(xAngle) * (1 + Math.Sin(xAngle));
                var footStation = (10 - .5 * factor) / (1 + .15 * factor);
                var radius = .5 + .15 * footStation;
                await HasVertex(new(footStation, footStation, 10 - (1 + Math.Sin(xAngle)) * radius), 1e-9);
                var held = frame.ToWorld(new Point3d(10 - 2 * factor, 10 - 2 * factor, 10 - 2 * (1 + Math.Sin(xAngle))));
                await Assert.That(vertices.Min(vertex => vertex.Point.OffsetFrom(held).Length)).IsGreaterThan(.1);
            }
        }
        else
        {
            await HasVertex(new(190d / 23, 190d / 23, 10), 1e-10);
        }
        if (count == 4)
        {
            await HasVertex(new(10d / 17, 10d / 17, 10), 1e-10);
            var inset = 770d / 409;
            await HasVertex(new(9.5 - .15 * inset, inset, 10), 1e-10);
            await HasVertex(new(inset, 9.5 - .15 * inset, 10), 1e-10);
        }
        var referenceVertices = rust[$"{name}-vertices"];
        for (var i = 0; i < referenceVertices.Length; i += 3)
            await HasVertex(new(referenceVertices[i], referenceVertices[i + 1], referenceVertices[i + 2]), 3e-7);
        await CheckSeams(body, frame, count, tolerance, xAngle, yAngle);

        var measured = BrepOperations.Measure(record, 1e-8);
        await Close(measured.SurfaceArea, native[7], .004);
        await Close(measured.Volume, native[8], .004);
        if (slanted)
        {
            var original = BrepOperations.Measure(BrepConverter.ToRecord(box), 1e-8);
            await Close(original.Volume, rust[$"{name}-source"][8], 1e-9);
            var shearX = Math.Tan(xAngle);
            var shearY = Math.Tan(yAngle);
            await Close(original.Volume, 1000 - 500 * (shearX + shearY) + (1000d / 3) * shearX * shearY, 1e-9);
            await Close(original.Volume - measured.Volume, IntegrateSlantedCut(xAngle, yAngle), .001);
        }
        else
        {
            await Close(1000 - measured.Volume, IntegrateRemovedVolume(count), .0006);
        }
        var samples = rust[$"{name}-samples"];
        for (var i = 0; i < samples.Length; i += 3)
        {
            var point = frame.ToWorld(new Point3d(samples[i], samples[i + 1], samples[i + 2]));
            var witness = body.ClosestPointTo(point, 1e-7);
            await Assert.That(witness.HasValue).IsTrue();
            await Close(witness!.Value.Distance, 0, 2e-4);
        }

        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        var nativeMesh = rust[$"{name}-mesh"];
        await Assert.That((observed.OpenEdges, observed.InvalidEdges, observed.Euler)).IsEqualTo((0, 0, 2));
        await Close(observed.Area, nativeMesh[5], 1.5);
        await Close(observed.Volume, nativeMesh[6], 1.5);

        var file = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: tolerance)]);
        var exchange = StepPart21.Parse(file.Text);
        var representation = exchange.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var restored = new StepGeometryReader(exchange, context).ReadSolid(file.Bodies.Single().Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(restored, validateTopology: true).IsManifoldSolid).IsTrue();
        var remeasured = BrepOperations.Measure(restored, 1e-8);
        await Close(remeasured.Volume, measured.Volume, 1e-5);

        async Task HasVertex(Point3d expected, double limit)
        {
            var point = frame.ToWorld(expected);
            await Close(vertices.Min(vertex => vertex.Point.OffsetFrom(point).Length), 0, limit);
        }
    }

    [Test]
    public async Task Should_round_every_selection_along_the_bottom_of_a_box()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 11, 8, 7);
        var all = Sides.Select(side => FindLaw(box, Frame3d.Identity,
            side with { Midpoint = new(side.Midpoint.X * 1.1, side.Midpoint.Y * .8, 0) })).ToArray();
        for (var mask = 1; mask < 16; mask++)
        {
            var laws = all.Where((_, i) => (mask & 1 << i) != 0).Reverse().ToArray();
            await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(box, laws, out var rounded)).IsTrue();
            await Assert.That(rounded!.IsManifoldSolid).IsTrue();
            await Assert.That(rounded.Faces.Length).IsEqualTo(6 + laws.Length);
            BrepConverter.ToRecord(rounded).ValidateTopology(requireMatchingTrimParameters: true);
        }
    }

    private static LinearRadiusEdge FindLaw(Brep body, Frame3d frame, Side side)
    {
        var pick = frame.ToWorld(side.Midpoint);
        var edges = body.Edges.ToArray();
        var index = Array.FindIndex(edges, edge =>
            edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(pick).Length < 1e-8);
        if (index < 0)
            return new(new(index), .5, 2);
        var point = frame.ToLocal(body.GetVertex(edges[index].StartVertex!.Value).Point);
        var forward = side.AlongY ? point.Y < side.Midpoint.Y : point.X < side.Midpoint.X;
        return new(new(index), forward ? .5 : 2, forward ? 2 : .5);
    }

    private static async Task CheckSeams(Brep body, Frame3d frame, int count, double tolerance, double angleX, double angleY)
    {
        var incidence = new Dictionary<BrepEdgeId, List<(BrepFace Face, BrepEdgeUse Use)>>();
        foreach (var face in body.Faces.ToArray())
        foreach (var use in body.Loops[face.Loops[0].Index].Edges.ToArray())
        {
            if (!incidence.TryGetValue(use.Edge, out var uses))
                incidence.Add(use.Edge, uses = []);
            uses.Add((face, use));
        }
        var seams = 0;
        foreach (var (id, uses) in incidence)
        {
            await Assert.That(uses.Count).IsEqualTo(2);
            await Assert.That(uses[0].Use.IsReversed).IsNotEqualTo(uses[1].Use.IsReversed);
            var meeting = uses.All(use => use.Face.SurfaceLabel is ConeFaceLabel);
            if (meeting)
                seams++;
            var edge = body.GetEdge(id);
            foreach (var fraction in new[] { .1, .32, .57, .89 })
            {
                var at = edge.Interval.Evaluate(fraction);
                var actual = edge.Curve.Evaluate(at);
                foreach (var (face, use) in uses)
                {
                    var uv = use.ParameterCurve.Evaluate(at);
                    var point = face.Surface.Evaluate(Math.Clamp(uv.X, face.Surface.DomainU.Start, face.Surface.DomainU.End),
                        Math.Clamp(uv.Y, face.Surface.DomainV.Start, face.Surface.DomainV.End));
                    await Close(point.OffsetFrom(actual).Length, 0, tolerance);
                }
                if (meeting)
                {
                    var local = frame.ToLocal(actual);
                    var residuals = Sides.Take(count)
                        .Select(side => Math.Abs(EnvelopeResidual(local, side, side.AlongY ? angleX : angleY))).Order().ToArray();
                    await Close(residuals[1], 0, 3e-7);
                }
            }
        }
        await Assert.That(seams).IsEqualTo(count == 2 ? 1 : 4);
    }

    private static double EnvelopeResidual(Point3d point, Side side, double angle)
    {
        var station = side.AlongY ? point.Y : point.X;
        var inset = side.AlongY ? point.X : point.Y;
        if (side.Upper)
            inset = 10 - inset;
        var d = 10 - point.Z;
        var (sin, cos) = Math.SinCos(angle);
        inset = inset * cos - d * sin;
        return (1 + sin) * (.5 + .15 * station) - inset - d -
            Math.Sqrt(DiagonalSquared(sin) * Math.Max(0, inset * d));
    }

    private static Brep CreateSlantedSource(Frame3d frame, double xAngle, double yAngle)
    {
        var original = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var tanX = Math.Tan(xAngle);
        var tanY = Math.Tan(yAngle);
        var vertices = original.Vertices.ToArray();
        for (var i = 0; i < vertices.Length; i++)
        {
            var point = vertices[i].Point;
            var depth = 10 - point.Z;
            vertices[i] = new(frame.ToWorld(new Point3d(point.X == 0 ? 0 : point.X - depth * tanX,
                point.Y == 0 ? 0 : point.Y - depth * tanY, point.Z)));
        }
        var edges = original.Edges.ToArray();
        for (var i = 0; i < edges.Length; i++)
        {
            var e = edges[i];
            var start = vertices[e.StartVertex!.Value.Index].Point;
            var end = vertices[e.EndVertex!.Value.Index].Point;
            edges[i] = e with { Curve = new LineSegment3d(start, end), Interval = new(0, 1) };
        }
        var loops = new BrepLoop[original.Loops.Length];
        var faces = original.Faces.ToArray();
        for (var i = 0; i < faces.Length; i++)
        {
            var id = faces[i].Loops[0];
            var uses = original.Loops[id.Index].Edges.ToArray();
            var points = Array.ConvertAll(uses, use =>
            {
                var edge = edges[use.Edge.Index];
                return vertices[(use.IsReversed ? edge.EndVertex : edge.StartVertex)!.Value.Index].Point;
            });
            if (!Frame3d.TryCreate(points[0], points[1].OffsetFrom(points[0]), points[3].OffsetFrom(points[0]), out var chart))
                throw new InvalidOperationException("Slanted test face is degenerate.");
            var uv = Array.ConvertAll(points, chart.DropToPlane);
            var bounds = new Bounds2d(uv.Min(point => point.X), uv.Min(point => point.Y), uv.Max(point => point.X), uv.Max(point => point.Y));
            faces[i] = new(BSplineSurface.CreatePlanePatch(chart, bounds), [id], firstSideIsReversed: false);
            for (var j = 0; j < uses.Length; j++)
            {
                var edge = edges[uses[j].Edge.Index];
                var start = chart.DropToPlane(vertices[edge.StartVertex!.Value.Index].Point);
                var end = chart.DropToPlane(vertices[edge.EndVertex!.Value.Index].Point);
                uses[j] = uses[j] with { ParameterCurve = new LineSegment3d(new(start.X, start.Y, 0), new(end.X, end.Y, 0)) };
            }
            loops[id.Index] = new(uses);
        }
        return new(vertices, edges, loops, faces, original.Shells.ToArray(), original.Regions.ToArray());
    }

    private static double IntegrateSlantedCut(double angleX, double angleY)
    {
        var (sinX, cosX) = Math.SinCos(angleX);
        var (sinY, cosY) = Math.SinCos(angleY);
        var alphaX = DiagonalSquared(sinX);
        var alphaY = DiagonalSquared(sinY);
        var tanX = sinX / cosX;
        var tanY = sinY / cosY;
        var volume = 0d;
        // At fixed depth the removed part is the union of two strips along the
        // upper sides. Solve the cutoff for X at each Y and integrate the strip.
        const int cells = 18;
        var width = Math.PI / (2 * cells);
        var nodes = GaussLegendreRule.GetNodes(16);
        for (var i = 0; i < cells; i++)
        foreach (var along in nodes)
        {
            var u = along.MapTo(i * width, (i + 1) * width);
            var (sinU, cosU) = Math.SinCos(u.Location);
            var d = 10 * sinU * sinU;
            var xMax = 10 - tanX * d;
            var yMax = 10 - tanY * d;
            for (var j = 0; j < cells; j++)
            foreach (var across in nodes)
            {
                var v = across.MapTo(j * width, (j + 1) * width);
                var (sinV, cosV) = Math.SinCos(v.Location);
                var y = yMax * sinV * sinV;
                var margin = (1 + sinX) * (.5 + .15 * y) - d;
                var root = margin <= 0 ? 0 : 2 * margin / (Math.Sqrt(alphaX * d) + Math.Sqrt(alphaX * d + 4 * margin));
                var first = xMax - root * root / cosX;
                var inset = (yMax - y) * cosY;
                var requiredRadius = (inset + d + Math.Sqrt(alphaY * inset * d)) / (1 + sinY);
                var second = (requiredRadius - .5) / .15;
                var cut = xMax - Math.Clamp(Math.Min(first, second), 0, xMax);
                volume += cut * 20 * sinU * cosU * u.Weight * 2 * yMax * sinV * cosV * v.Weight;
            }
        }
        return volume;
    }

    private static double DiagonalSquared(double sine) =>
        2 * (1 - sine) * (1 + .15 * .15 * (1 + sine) / (1 - sine));

    private static double IntegrateRemovedVolume(int count)
    {
        // For a plan point, each source law gives the depth of the removed side from
        // a quadratic in sqrt(depth). Take the union by selecting the largest depth.
        var coordinates = new List<(double Location, double Weight)>();
        const int cells = 40;
        var width = Math.PI / (2 * cells);
        for (var i = 0; i < cells; i++)
        foreach (var node in GaussLegendreRule.GetNodes(12))
        {
            var sample = node.MapTo(i * width, (i + 1) * width);
            var (sin, cos) = Math.SinCos(sample.Location);
            coordinates.Add((10 * sin * sin, 20 * sin * cos * sample.Weight));
        }
        var volume = 0d;
        foreach (var x in coordinates)
        foreach (var y in coordinates)
        {
            var depth = 0d;
            for (var i = 0; i < count; i++)
            {
                var side = Sides[i];
                var station = side.AlongY ? y.Location : x.Location;
                var inset = side.AlongY ? x.Location : y.Location;
                if (side.Upper)
                    inset = 10 - inset;
                var remaining = .5 + .15 * station - inset;
                if (remaining <= 0)
                    continue;
                var linear = Math.Sqrt(2 * (1 + .15 * .15) * inset);
                var root = 2 * remaining / (linear + Math.Sqrt(linear * linear + 4 * remaining));
                depth = Math.Max(depth, root * root);
            }
            volume += depth * x.Weight * y.Weight;
        }
        return volume;
    }

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
