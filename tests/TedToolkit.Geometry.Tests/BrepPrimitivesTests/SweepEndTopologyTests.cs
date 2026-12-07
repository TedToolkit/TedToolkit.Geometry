using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SweepEndTopologyTests
{
    private const string Fixture = "sweep_end_topology";
    private const string Reference = "TEDTOOLKIT_SWEEP_END_TOPOLOGY_REFERENCE";
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Point3d Corner = new(2, 1, 0);

    [Test]
    [Arguments("translate-vertex")]
    [Arguments("translate-edge")]
    [Arguments("translate-face")]
    [Arguments("translate-adjacent")]
    [Arguments("rotate-edge")]
    [Arguments("rotate-hole")]
    [Arguments("rotate-full-edge")]
    [Arguments("rotate-full-face")]
    [Arguments("rotate-fixed-vertex")]
    public async Task Should_match_detached_topology_and_source_correspondence(string name)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var source = name switch
        {
            "rotate-hole" => BrepPrimitives.CreatePlanarFaces(Ring()),
            "translate-adjacent" => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(Corner.OffsetFrom(default)), 3, 2, 2),
            _ => BrepPrimitives.CreatePlanarFaces(Rectangle()),
        };

        BrepFaceId[] faces = name switch
        {
            "translate-face" or "rotate-hole" or "rotate-full-face" => [new(0)],
            "translate-adjacent" => [FindFace(source, b => Math.Abs(b.Min.Z - 2) < 1e-10 && Math.Abs(b.Max.Z - 2) < 1e-10),
                FindFace(source, b => Math.Abs(b.Min.Y - 1) < 1e-10 && Math.Abs(b.Max.Y - 1) < 1e-10)],
            _ => [],
        };
        BrepEdgeId[] edges = name.EndsWith("edge", StringComparison.Ordinal) || name == "translate-face"
            ? [new(Array.FindIndex(source.Edges.ToArray(), edge => AtMiddle(edge).OffsetFrom(new(2, 2, 0)).Length < 1e-10))]
            : [];
        BrepVertexId[] vertices = name.EndsWith("vertex", StringComparison.Ordinal) || name == "translate-face"
            ? [new(Array.FindIndex(source.Vertices.ToArray(), vertex => vertex.Point == Corner))]
            : [];
        if (name == "rotate-fixed-vertex")
        {
            var edit = source.Vertices.ToArray();
            edit[vertices[0].Index] = edit[vertices[0].Index] with { Tolerance = .001 };
            source = new(edit, source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
                source.Shells.ToArray(), source.Regions.ToArray(), source.Tolerance);
        }

        var selection = new BrepSweepSelection(source, faces, edges, vertices);
        var translation = name.StartsWith("translate", StringComparison.Ordinal);
        var full = name.StartsWith("rotate-full", StringComparison.Ordinal);
        var displacement = Z.Scale(4);
        var axis = new Line3d(full ? default : name == "rotate-fixed-vertex" ? Corner : new(1, -2, 0), Z);
        var angle = full ? Math.Tau : double.DegreesToRadians(-75);
        if (native[0] == 0)
        {
            Action build = () => source.CopyRotatedSweepEnd(selection, axis, angle);
            await Assert.That(build).Throws<ArgumentException>();
            return;
        }

        var copy = translation ? source.CopyTranslatedSweepEnd(selection, displacement) : source.CopyRotatedSweepEnd(selection, axis, angle);
        var body = copy.Body;
        var motion = translation ? Transform3d.CreateTranslation(displacement) : SweepPathQueries.GetRotationSweepTransform(axis, angle);
        await Assert.That(copy.Source).IsSameReferenceAs(source);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[3]);
        await Assert.That(copy.Vertices.Count).IsEqualTo((int)native[4]);
        await Assert.That(copy.Edges.Count).IsEqualTo((int)native[5]);
        await Assert.That(copy.Faces.Count).IsEqualTo((int)native[6]);
        await Assert.That(copy.Vertices.Values.Distinct().Count() + copy.Edges.Values.Distinct().Count() + copy.Faces.Values.Distinct().Count())
            .IsEqualTo((int)native[7]);
        await CheckPoints(body.Vertices.ToArray().Select(vertex => vertex.Point), native, 8);
        await CheckPoints(body.Edges.ToArray().Select(AtMiddle), native, 8 + 3 * body.Vertices.Length);

        foreach (var (original, result) in copy.Vertices)
            await Assert.That(body.GetVertex(result).Point.OffsetFrom(motion.Transform(source.GetVertex(original).Point)).Length).IsLessThan(1e-10);
        foreach (var (original, result) in copy.Edges)
            await Assert.That(AtMiddle(body.GetEdge(result)).OffsetFrom(motion.Transform(AtMiddle(source.GetEdge(original)))).Length).IsLessThan(1e-10);
        foreach (var (original, result) in copy.Faces)
        {
            var from = source.GetFace(original);
            var to = body.GetFace(result);
            await Assert.That(to.ModeledDomain).IsEqualTo(from.ModeledDomain);
            var domain = from.Surface.ActiveSurfaceBounds;
            Point2d uv = new(double.Lerp(domain.Min.X, domain.Max.X, .29), double.Lerp(domain.Min.Y, domain.Max.Y, .61));
            await Assert.That(to.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(motion.Transform(from.Surface.Evaluate(uv.X, uv.Y))).Length)
                .IsLessThan(1e-10);
        }
        if (name == "translate-adjacent")
        {
            var shared = BoundaryEdges(source, faces[0]).Intersect(BoundaryEdges(source, faces[1])).Single();
            var first = BoundaryEdges(body, copy.Faces[faces[0]]);
            var second = BoundaryEdges(body, copy.Faces[faces[1]]);
            await Assert.That(first.Contains(copy.Edges[shared])).IsTrue();
            await Assert.That(first.Intersect(second).Count()).IsEqualTo(0);
        }
        if (name == "translate-vertex")
            await Assert.That(body.Shells[0].Vertex).IsEqualTo(copy.Vertices[vertices[0]]);
        if (edges.Length == 1 && faces.Length == 0)
            await Assert.That(body.Shells[0].WireEdges.ToArray().Single()).IsEqualTo(copy.Edges[edges[0]]);

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecord(body)))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        if (name == "rotate-hole")
        {
            await Assert.That(BrepOperations.Measure(record, 1e-7).SurfaceArea).IsEqualTo(3 * Math.PI).Within(1e-6);
            await Assert.That(BrepTessellator.TessellateAll(record, curvedEdgeSegments: 32).Triangles.Length).IsGreaterThan(0);
        }
    }

    [Test]
    public async Task Should_limit_moving_repetitions_and_dispatch_stationary_or_full_sweeps()
    {
        var native = await SolidCoreReference.ReadObservations(Fixture, Reference);
        var profile = Array.ConvertAll(Rectangle(), curve => ((LineSegment3d)curve).ToBSplineCurve());
        var wire = new LineSegment3d(new(2, 0, 0), new(2, 0, 1)).ToBSplineCurve();
        var atLimit = BrepPrimitives.CreateLinearSweep([wire], new(0, 1, 0), 1, repetitions: 4096, capEnds: false);
        await Assert.That(native["budget-at-limit"].Single()).IsEqualTo(1);
        await Assert.That(atLimit.Faces.Length).IsEqualTo(4096);
        await Assert.That(native["budget-over-limit"].Single()).IsEqualTo(0);
        await Assert.That(native["budget-linear-over"].Single()).IsEqualTo(0);
        await Assert.That(native["budget-rotation-over"].Single()).IsEqualTo(0);
        Action linear = () => BrepPrimitives.CreateLinearSweep(profile, Z, 1, repetitions: 4097);
        Action rotation = () => BrepPrimitives.CreateRotationalSweep([wire], default, Z, .01, repetitions: 4097);
        await Assert.That(linear).Throws<ArgumentOutOfRangeException>();
        await Assert.That(rotation).Throws<ArgumentOutOfRangeException>();

        var stationary = BrepPrimitives.CreateLinearSweep(profile, Z, 0, repetitions: 4097);
        var full = BrepPrimitives.CreateRotationalSweep([wire], default, Z, 360, repetitions: 4097);
        await Assert.That(stationary.Faces.Length).IsEqualTo((int)native["budget-linear-stationary"][1]);
        await Assert.That(full.Faces.Length).IsEqualTo((int)native["budget-rotation-full"][1]);
    }

    [Test]
    public async Task Should_reject_foreign_selections_and_allow_empty_copies()
    {
        var source = BrepPrimitives.CreatePlanarFaces(Rectangle());
        var foreign = BrepPrimitives.CreatePlanarFaces(Rectangle());
        Action build = () => source.CopyTranslatedSweepEnd(new(foreign), Z);
        await Assert.That(build).Throws<ArgumentException>();
        var empty = source.CopyTranslatedSweepEnd(new(source), Z);
        await Assert.That(empty.Body.Faces.Length).IsEqualTo(0);
        await Assert.That(empty.Body.Regions.Length).IsEqualTo(1);
        await Assert.That(empty.Vertices.Count + empty.Edges.Count + empty.Faces.Count).IsEqualTo(0);
    }

    private static async Task CheckPoints(IEnumerable<Point3d> points, double[] native, int index)
    {
        var remaining = points.ToList();
        while (remaining.Count > 0)
        {
            Point3d expected = new(native[index], native[index + 1], native[index + 2]);
            var best = remaining.FindIndex(point => point.OffsetFrom(expected).Length < 1e-9);
            await Assert.That(best).IsGreaterThanOrEqualTo(0);
            remaining.RemoveAt(best);
            index += 3;
        }
    }

    private static BrepFaceId FindFace(Brep body, Predicate<Bounds3d> matches) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(face => matches(body.GetFaceBounds(face, modelTolerance: 0)));

    private static IEnumerable<BrepEdgeId> BoundaryEdges(Brep body, BrepFaceId face) =>
        body.GetFace(face).Loops.ToArray().SelectMany(loop => body.GetLoop(loop).Edges.ToArray().Select(use => use.Edge));

    private static Point3d AtMiddle(BrepEdge edge) => edge.Curve.Evaluate(edge.Interval.Midpoint);

    private static ICurve3d[] Rectangle()
    {
        Point3d[] points = [Corner, new(5, 1, 0), new(5, 3, 0), new(2, 3, 0)];
        return [.. points.Select((point, i) => new LineSegment3d(point, points[(i + 1) % points.Length]))];
    }

    private static ICurve3d[] Ring()
    {
        var frame = Frame3d.Identity.Translate(new(5, 0, 0));
        return [new Circle3d(frame, 2), new Circle3d(frame, 1)];
    }
}
