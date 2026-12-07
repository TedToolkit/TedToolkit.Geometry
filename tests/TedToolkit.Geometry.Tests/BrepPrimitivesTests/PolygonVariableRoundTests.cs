using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class PolygonVariableRoundTests
{
    private const double Height = 10;
    private const double Tolerance = 1e-7;

    private readonly record struct Cut(Point3d Start, Point3d End, Vector3d Axis, Vector3d Inward, double Radius, double Slope)
    {
        public double RadiusAt(Point3d point) => Radius + Slope * point.OffsetFrom(Start).Dot(Axis);
        public double Inset(Point3d point) => point.OffsetFrom(Start).Dot(Inward);
    }

    [Test]
    [Arguments("skew-two", 2, .5, 2d)]
    [Arguments("skew-four", 4, .5, 2d)]
    [Arguments("triangle", 3, .4, 1.3)]
    [Arguments("pentagon", 5, .4, 1.3)]
    public async Task Should_match_the_pinned_rounds_along_a_polygon(string name, int count, double firstRadius, double lastRadius)
    {
        var frame = Frame3d.Identity;
        if (name is "skew-four" or "pentagon")
            await Assert.That(Frame3d.TryCreate(new(-7, .25, 9), new(.6, .8, 0), new(-.48, .36, .8), out frame)).IsTrue();
        var footprint = Footprint(name);
        var source = CreatePrism(footprint, frame);
        var native = await SolidCoreReference.ReadObservations("variable_edge_junctions", "TEDTOOLKIT_VARIABLE_EDGE_JUNCTIONS_SOLIDCORE_REFERENCE");
        var orientations = ReadVertices(native[$"{name}-orientations"]);
        await Assert.That(orientations.Length).IsEqualTo(2 * count);
        var center = new Point3d(footprint.Average(point => point.X), footprint.Average(point => point.Y), Height);
        var laws = new LinearRadiusEdge[count];
        var cuts = new Cut[count];
        for (var i = 0; i < count; i++)
        {
            var a = orientations[2 * i];
            var b = orientations[2 * i + 1];
            var chord = b.OffsetFrom(a);
            var axis = chord.Divide(chord.Length);
            var normal = new Vector3d(-axis.Y, axis.X, 0);
            if (normal.Dot(center.OffsetFrom(a)) < 0)
                normal = normal.Scale(-1);
            cuts[i] = new(a, b, axis, normal, firstRadius, (lastRadius - firstRadius) / chord.Length);
            var id = PickEdge(source, frame.ToWorld(a.Midpoint(b)));
            await Assert.That(id.Index).IsGreaterThanOrEqualTo(0);
            var start = source.GetVertex(source.GetEdge(id).StartVertex!.Value).Point;
            laws[i] = start.OffsetFrom(frame.ToWorld(a)).Length <= Tolerance
                ? new(id, firstRadius, lastRadius) : new(id, lastRadius, firstRadius);
        }

        var inputRecord = await CheckBody(source, frame, native[$"{name}-source"], native[$"{name}-source-vertices"]);
        var inputMeasures = BrepOperations.Measure(inputRecord, 1e-9);
        var sourceVolume = FootprintArea(footprint) * Height;
        await Close(inputMeasures.Volume, sourceVolume, 1e-8);
        await Close(inputMeasures.Volume, native[$"{name}-source"][5], 1e-8);
        await CheckMesh(inputRecord, native[$"{name}-source-mesh"]);

        await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(source, laws, out var rounded, Tolerance)).IsTrue();
        var body = rounded!;
        var expected = native[name];
        var record = await CheckBody(body, frame, expected, native[$"{name}-vertices"]);
        var junctions = await CheckTopRailContacts(body, frame, cuts);
        await CheckTrims(body, frame, cuts, junctions);

        var measured = BrepOperations.Measure(record, 1e-9);
        await Close(measured.SurfaceArea, expected[4], .003);
        await Close(measured.Volume, expected[5], .003);
        await Close(sourceVolume - measured.Volume, IntegrateRemoved(footprint, cuts), .001);
        await CheckMesh(record, native[$"{name}-mesh"]);

        var exchange = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: Tolerance)]);
        var part = StepPart21.Parse(exchange.Text);
        var representation = part.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var restored = new StepGeometryReader(part, context).ReadSolid(exchange.Bodies.Single().Solids.Single());
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(restored, validateTopology: true).IsManifoldSolid).IsTrue();
        await Close(BrepOperations.Measure(restored, 1e-9).Volume, measured.Volume, 2e-5);
    }

    [Test]
    public async Task Should_reject_overlapping_nonadjacent_rounds_that_fit_individually()
    {
        var body = CreatePrism([new(0, 0), new(10, 0), new(12, 5), new(0, 5)], Frame3d.Identity);
        var first = PickEdge(body, new(5, 0, Height));
        var second = PickEdge(body, new(6, 5, Height));
        LinearRadiusEdge[] laws = [new(first, 3, 3), new(second, 3, 3)];
        foreach (var law in laws)
            await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(body, [law], out var single) && single.IsManifoldSolid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryRoundEdgesWithLinearRadius(body, laws, out var combined)).IsFalse();
        await Assert.That(combined).IsNull();
    }

    private static Point2d[] Footprint(string name) => name switch
    {
        "triangle" => [new(0, 0), new(10, 0), new(0, 10)],
        "pentagon" => [new(0, 0), new(12, 0), new(12, 9), new(9, 12), new(0, 12)],
        _ => [new(0, 0), new(10 - 10 * Math.Tan(Math.PI / 12), 0), new(10, 10), new(0, 10)]
    };

    private static Brep CreatePrism(Point2d[] footprint, Frame3d frame)
    {
        var points = Array.ConvertAll(footprint, point => frame.ToWorld(new Point3d(point.X, point.Y, 0)));
        var profile = new BSplineCurve[points.Length];
        for (var i = 0; i < profile.Length; i++)
            profile[i] = new LineSegment3d(points[i], points[(i + 1) % profile.Length]).ToBSplineCurve();
        return BrepPrimitives.CreateLinearSweep(profile, frame.ZAxis, Height);
    }

    private static BrepEdgeId PickEdge(Brep body, Point3d pick) => new(Array.FindIndex(body.Edges.ToArray(), edge =>
        edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(pick).Length <= Tolerance));

    private static async Task<BrepRecord> CheckBody(Brep body, Frame3d frame, double[] expected, double[] vertices)
    {
        await Assert.That(body.IsManifoldSolid).IsTrue();
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(counts.SequenceEqual(expected[..4])).IsTrue();
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var actual = body.Vertices.ToArray().Select(vertex => frame.ToLocal(vertex.Point)).ToArray();
        foreach (var point in ReadVertices(vertices))
            await HasVertex(actual, point, 4e-7);
        return record;
    }

    private static async Task<int> CheckTopRailContacts(Brep body, Frame3d frame, Cut[] cuts)
    {
        var actual = body.Vertices.ToArray().Select(vertex => frame.ToLocal(vertex.Point)).ToArray();
        var count = 0;
        for (var i = 0; i < cuts.Length; i++)
        for (var j = i + 1; j < cuts.Length; j++)
        {
            var a = cuts[i];
            var b = cuts[j];
            if (!SharedCorner(a, b))
                continue;
            count++;
            var normalA = a.Inward.Subtract(a.Axis.Scale(a.Slope));
            var normalB = b.Inward.Subtract(b.Axis.Scale(b.Slope));
            var rhsA = a.Radius + a.Start.OffsetFrom(default).Dot(normalA);
            var rhsB = b.Radius + b.Start.OffsetFrom(default).Dot(normalB);
            var determinant = normalA.X * normalB.Y - normalA.Y * normalB.X;
            var expected = new Point3d((rhsA * normalB.Y - rhsB * normalA.Y) / determinant,
                (normalA.X * rhsB - normalB.X * rhsA) / determinant, Height);
            await HasVertex(actual, expected, 1e-9);
        }
        return count;

        static bool SharedCorner(Cut a, Cut b) => a.Start.OffsetFrom(b.Start).Length <= Tolerance ||
            a.Start.OffsetFrom(b.End).Length <= Tolerance || a.End.OffsetFrom(b.Start).Length <= Tolerance ||
            a.End.OffsetFrom(b.End).Length <= Tolerance;
    }

    private static async Task CheckTrims(Brep body, Frame3d frame, Cut[] cuts, int expectedJunctions)
    {
        var incidence = new Dictionary<BrepEdgeId, List<(BrepFace Face, BrepEdgeUse Use)>>();
        foreach (var face in body.Faces.ToArray())
        foreach (var use in body.GetLoop(face.Loops[0]).Edges.ToArray())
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
            var junction = uses.All(use => use.Face.SurfaceLabel is ConeFaceLabel);
            if (junction)
                junctions++;
            var edge = body.GetEdge(id);
            foreach (var fraction in new[] { .18, .39, .62, .85 })
            {
                var at = edge.Interval.Evaluate(fraction);
                var point = edge.Curve.Evaluate(at);
                foreach (var (face, use) in uses)
                {
                    var uv = use.ParameterCurve.Evaluate(at);
                    var u = Math.Clamp(uv.X, face.Surface.DomainU.Start, face.Surface.DomainU.End);
                    var v = Math.Clamp(uv.Y, face.Surface.DomainV.Start, face.Surface.DomainV.End);
                    await Close(double.Hypot(u - uv.X, v - uv.Y), 0, 1e-11);
                    var lifted = face.Surface.Evaluate(u, v);
                    await Close(point.OffsetFrom(lifted).Length, 0, Tolerance);
                }
                if (junction)
                {
                    var local = frame.ToLocal(point);
                    var depth = Math.Max(0, Height - local.Z);
                    var residuals = cuts.Select(cut =>
                    {
                        var inset = Math.Max(0, cut.Inset(local));
                        return Math.Abs(inset + depth + Math.Sqrt(2 * (1 + cut.Slope * cut.Slope) * inset * depth) - cut.RadiusAt(local));
                    }).Order().ToArray();
                    await Close(residuals[1], 0, 5e-7);
                }
            }
        }
        await Assert.That(junctions).IsEqualTo(expectedJunctions);
    }

    private static double FootprintArea(Point2d[] polygon)
    {
        var twiceArea = 0d;
        for (var i = 0; i < polygon.Length; i++)
        {
            var a = polygon[i];
            var b = polygon[(i + 1) % polygon.Length];
            twiceArea += a.X * b.Y - a.Y * b.X;
        }
        return twiceArea / 2;
    }

    private static double IntegrateRemoved(Point2d[] polygon, Cut[] cuts)
    {
        // Integrate the maximum removed depth over a triangulation of the source cap.
        // Sine-squared coordinates resolve the square roots at its boundary.
        var coordinates = new List<(double Value, double Weight)>();
        const int cells = 36;
        var width = Math.PI / (2 * cells);
        for (var i = 0; i < cells; i++)
        foreach (var node in GaussLegendreRule.GetNodes(12))
        {
            var sample = node.MapTo(i * width, (i + 1) * width);
            var (sine, cosine) = Math.SinCos(sample.Location);
            coordinates.Add((sine * sine, 2 * sine * cosine * sample.Weight));
        }
        var volume = 0d;
        for (var i = 1; i + 1 < polygon.Length; i++)
        {
            var origin = new Point3d(polygon[0].X, polygon[0].Y, Height);
            var a = new Vector3d(polygon[i].X - origin.X, polygon[i].Y - origin.Y, 0);
            var b = new Vector3d(polygon[i + 1].X - origin.X, polygon[i + 1].Y - origin.Y, 0);
            var twiceArea = a.Cross(b).Length;
            foreach (var across in coordinates)
            {
                var direction = a.Scale(1 - across.Value).Add(b.Scale(across.Value));
                var widthWeight = twiceArea * across.Weight;
                foreach (var along in coordinates)
                {
                    var point = origin.Along(direction, along.Value);
                    var depth = 0d;
                    foreach (var cut in cuts)
                    {
                        var inset = Math.Max(0, cut.Inset(point));
                        var margin = cut.RadiusAt(point) - inset;
                        if (margin <= 0)
                            continue;
                        var linear = Math.Sqrt(2 * (1 + cut.Slope * cut.Slope) * inset);
                        var root = 2 * margin / (linear + Math.Sqrt(linear * linear + 4 * margin));
                        depth = Math.Max(depth, root * root);
                    }
                    volume += depth * along.Value * along.Weight * widthWeight;
                }
            }
        }
        return volume;
    }

    private static async Task CheckMesh(BrepRecord record, double[] native)
    {
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measured.OpenEdges, measured.InvalidEdges, measured.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(native[2..5].SequenceEqual([0d, 0d, 2d])).IsTrue();
        await Close(measured.Area, native[5], .75);
        await Close(measured.Volume, native[6], .75);
    }

    private static Point3d[] ReadVertices(double[] coordinates) => Array.ConvertAll(coordinates.Chunk(3).ToArray(),
        xyz => new Point3d(xyz[0], xyz[1], xyz[2]));

    private static Task HasVertex(Point3d[] vertices, Point3d point, double tolerance) =>
        Close(vertices.Min(vertex => vertex.OffsetFrom(point).Length), 0, tolerance);

    private static async Task Close(double actual, double expected, double tolerance) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThanOrEqualTo(tolerance);
}
