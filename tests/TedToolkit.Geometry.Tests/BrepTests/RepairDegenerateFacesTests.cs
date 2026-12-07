using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RepairDegenerateFacesTests
{
    /// <summary>Checks native candidates and the topology left by squeezing and removing the released boundary.</summary>
    [Test]
    [Arguments("ordinary")]
    [Arguments("thin-sheet")]
    [Arguments("thin-split")]
    [Arguments("mixed")]
    [Arguments("shared-edge")]
    [Arguments("point-loop")]
    [Arguments("sphere")]
    public async Task Should_match_native_face_healing(string name)
    {
        var native = await SolidCoreReference.ReadObservations("healing_degenerate_faces", "TEDTOOLKIT_HEALING_DEGENERATE_FACES_REFERENCE");
        var source = CreateFixture(name);
        await Compare(Counts(source), native[$"{name}-before"], "starting topology");

        var result = source.RepairDegenerateFaces();
        await Compare(Coordinates(result.Candidates.Select(id => FaceAnchor(source, id))), native[$"{name}-candidates"], "candidate anchors");
        await Assert.That(result.RemovedFaces.SequenceEqual(result.Candidates)).IsTrue();
        await Assert.That(result.RefusedFaces.Length).IsEqualTo(0);
        await CompareOutput(result.Body);
        await Compare(Counts(source), native[$"{name}-before"], "source after repair");
        if (result.Candidates.IsEmpty)
            await Assert.That(ReferenceEquals(result.Body, source)).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(source);
        if (name == "point-loop")
            await Assert.That(() => BrepConverter.ToKernel(record)).Throws<ArgumentException>();
        var portable = BrepOperations.RepairDegenerateFaces(record);
        await Assert.That(portable.RemovedFaces.SequenceEqual(result.RemovedFaces)).IsTrue();
        var exchanged = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(portable.Body))!;
        await CompareOutput(BrepConverter.ToKernel(exchanged, validateTopology: true));
        await Assert.That(() => source.RepairDegenerateFaces(new(canceled: true))).Throws<OperationCanceledException>();

        async Task CompareOutput(Brep body)
        {
            await Compare(Counts(body), native[$"{name}-after"], "result topology");
            await Compare(Coordinates(body.Vertices.ToArray().Select(vertex => vertex.Point)), native[$"{name}-positions"], "retained vertices");
            await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        }
    }

    private static Brep CreateFixture(string name)
    {
        Brep body = name switch
        {
            "ordinary" => Panel(default, 1),
            "thin-sheet" => Panel(default, .01),
            "thin-split" => Panel(default, .01, split: true),
            "mixed" => BrepStitcher.Compose([Panel(default, .01), Panel(new(6, 0, 0), 1), Panel(new(12, 0, 0), .01, split: true), LowerTopology()]),
            "shared-edge" => BrepStitcher.StitchAndOrient([Panel(default, .01), Panel(new(0, .01, 0), 1)]),
            "point-loop" => PointLoop(),
            "sphere" => BrepPrimitives.CreateSphere(Frame3d.Identity, 2),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var thinEdges = Enumerable.Range(0, body.Faces.Length)
            .Select(i => new BrepFaceId(i))
            .Where(id => name is "thin-sheet" or "thin-split" ||
                name == "mixed" && FaceAnchor(body, id).X != 6 ||
                name == "shared-edge" && FaceAnchor(body, id).Y == 0)
            .SelectMany(id => body.GetFaceEdgeIds(id))
            .ToHashSet();
        var edges = body.Edges.ToArray().Select((edge, i) => thinEdges.Contains(new(i)) ? edge with { Tolerance = .02 } : edge).ToArray();
        var radial = Enumerable.Range(0, edges.Length).Select(body.GetAuthoredRadialUses).ToArray();
        return new(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(),
            body.Regions.ToArray(), radial, tolerance: .025);
    }

    private static Brep Panel(Point3d origin, double width, bool split = false)
    {
        var corners = new List<Point3d> { origin };
        if (split)
            corners.Add(origin with { X = origin.X + 1.5 });
        corners.AddRange([origin with { X = origin.X + 4 }, new(origin.X + 4, origin.Y + width, origin.Z),
            origin with { Y = origin.Y + width }]);
        var edges = corners.Select((corner, i) => (ICurve3d)new LineSegment3d(corner, corners[(i + 1) % corners.Count])).ToArray();
        return BrepPrimitives.CreatePlanarFaces(edges);
    }

    private static Brep LowerTopology()
    {
        Point3d start = new(20, 0, 0), end = new(21, 0, 0);
        return new([new(start), new(end), new(new(23, 0, 0))],
            [new(new LineSegment3d(start, end), new(0, 1), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)]), new(new(0), [], null, new(2))], [new(true, [new(0), new(1)])]);
    }

    private static Brep PointLoop()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        return new([new(default(Point3d))], [], [new([], new(0))], [new(plane, new(0, 0, 1, 1), [new(0)])],
            [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])]);
    }

    private static Point3d FaceAnchor(Brep body, BrepFaceId id)
    {
        var points = new List<Point3d>();
        foreach (var loopId in body.GetFace(id).Loops)
        {
            var loop = body.GetLoop(loopId);
            if (loop.Vertex is { } vertex)
                points.Add(body.GetVertex(vertex).Point);
            foreach (var use in loop.Edges)
            {
                var edge = body.GetEdge(use.Edge);
                if (edge.StartVertex is { } start)
                    points.Add(body.GetVertex(start).Point);
                if (edge.EndVertex is { } end)
                    points.Add(body.GetVertex(end).Point);
            }
        }
        return Ordered(points).First();
    }

    private static double[] Counts(Brep body)
    {
        var shells = body.Shells.ToArray();
        return [body.Faces.Length, body.Edges.Length, body.Vertices.Length, shells.Sum(shell => shell.WireEdges.Length),
            shells.Count(shell => shell.Vertex.HasValue), shells.Length, body.Regions.Length];
    }

    private static IOrderedEnumerable<Point3d> Ordered(IEnumerable<Point3d> points) =>
        points.OrderBy(point => point.X).ThenBy(point => point.Y).ThenBy(point => point.Z);

    private static IEnumerable<double> Coordinates(IEnumerable<Point3d> points) =>
        Ordered(points).SelectMany(point => new[] { point.X, point.Y, point.Z });

    private static Task Compare(IEnumerable<double> actual, double[] expected, string label) =>
        HealingTopologyCases.CompareNumbers(actual, expected, label);
}
