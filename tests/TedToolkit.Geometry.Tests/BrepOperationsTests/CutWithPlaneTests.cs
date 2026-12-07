using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CutWithPlaneTests
{
    [Test]
    [Arguments("mid")]
    [Arguments("oblique")]
    [Arguments("outside-retain")]
    [Arguments("outside-remove")]
    [Arguments("coplanar")]
    [Arguments("reversed")]
    [Arguments("cylinder")]
    [Arguments("sheet")]
    [Arguments("loose-cube-cut")]
    [Arguments("loose-cube-miss")]
    [Arguments("mixed-cut")]
    [Arguments("mixed-no-faces")]
    [Arguments("wire-cross")]
    [Arguments("wire-cross-reversed")]
    [Arguments("wire-negative")]
    [Arguments("wire-positive")]
    [Arguments("wire-touch")]
    [Arguments("wire-coplanar")]
    [Arguments("wire-circle")]
    [Arguments("wire-rational")]
    public async Task Should_match_the_open_halfspace_cut(string key)
    {
        var observations = await ReadReference();
        var native = observations[key];
        var (source, plane) = key switch
        {
            "mid" => (Box(), new Plane3d(new(0, 0, 1.5), new(0, 0, 1))),
            "oblique" => (Box(), new Plane3d(new(0, 0, 1.5), new(.4, .7, 1))),
            "outside-retain" => (Box(), new Plane3d(new(0, 0, 5), new(0, 0, 1))),
            "outside-remove" => (Box(), new Plane3d(new(0, 0, -2), new(0, 0, 1))),
            "coplanar" => (Box(), new Plane3d(default, new(0, 0, 1))),
            "reversed" => (Box(), new Plane3d(new(0, 0, 1.5), new(0, 0, -1))),
            "cylinder" => (BrepPrimitives.CreateCylinder(Frame3d.Identity, 1.5, 4), new Plane3d(new(0, 0, 2), new(0, 0, 1))),
            "sheet" => (BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3), new Plane3d(new(1, 0, 0), new(1, 0, 0))),
            "loose-cube-cut" => (LooseCube(), new Plane3d(new(0, 0, 1), new(0, 0, 1))),
            "loose-cube-miss" => (LooseCube(), new Plane3d(new(0, 0, 8), new(0, 0, 1))),
            "mixed-cut" => (MixedBody(1.5), new Plane3d(new(0, 0, 1.5), new(0, 0, 1))),
            "mixed-no-faces" => (MixedBody(-2), new Plane3d(new(0, 0, -2), new(0, 0, 1))),
            _ when key.StartsWith("wire-", StringComparison.Ordinal) => (Wire(key), new Plane3d(default, new(1, 0, 0))),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var input = BrepConverter.ToRecordWithRadialUses(source);
        var result = BrepOperations.CutWithPlane(input, plane);
        var cut = BrepConverter.ToKernel(result, validateTopology: true);
        var report = cut.CheckBrep(BrepValidationLevel.Full);
        var findings = string.Join(", ", report.Findings.Select(finding => finding.ToString()));
        if (key.StartsWith("loose-cube", StringComparison.Ordinal))
        {
            // The native fixture's independently made faces have NULL surface-owner pointers.
            await Assert.That(native[4]).IsEqualTo(0);
            await Assert.That(source.Edges.Length).IsEqualTo(24);
            await Assert.That(report.IsValid).IsTrue().Because($"{key} {findings}");
        }
        else
            await Assert.That(report.IsValid).IsEqualTo(native[4] == 1).Because($"{key} {findings}");
        await Assert.That(cut.Faces.Length).IsEqualTo((int)native[0]).Because(key);
        await Assert.That(cut.Edges.Length).IsEqualTo((int)native[1]).Because(key);
        await Assert.That(cut.Vertices.Length).IsEqualTo((int)native[2]).Because(key);
        await Assert.That(cut.IsManifoldSolid).IsEqualTo(native[3] == 1).Because(key);
        await Assert.That(Math.Abs(cut.GetSurfaceArea() - native[7])).IsLessThanOrEqualTo(2e-6).Because(key);
        await Assert.That(cut.Tolerance).IsEqualTo(source.Tolerance);
        if (key is "outside-retain" or "wire-negative" or "wire-coplanar")
            await Assert.That(ReferenceEquals(result, input)).IsTrue();

        var vertices = cut.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        for (var i = 8; i < native.Length; i += 3)
        {
            var reference = new Point3d(native[i], native[i + 1], native[i + 2]);
            var match = vertices.FindIndex(point => point.OffsetFrom(reference).Length <= 2e-8);
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"{key} vertex {reference}");
            vertices.RemoveAt(match);
        }
        var planeEdges = new List<BrepEdgeId>();
        for (var i = 0; i < cut.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            var edge = cut.GetEdge(id);
            var heights = Enumerable.Range(0, 5).Select(index => Height(edge.Curve.Evaluate(edge.Interval.Evaluate(index / 4d),
                index == 4 ? SplineKnotSide.Left : SplineKnotSide.Right))).ToArray();
            await Assert.That(heights.Max()).IsLessThanOrEqualTo(2e-8).Because(key);
            if (heights.All(height => Math.Abs(height) <= 1e-8))
                planeEdges.Add(id);
        }
        await Assert.That(planeEdges.Count).IsEqualTo((int)native[5]);
        await Assert.That(Math.Abs(planeEdges.Sum(id => cut.GetEdgeLength(id)) - native[6])).IsLessThanOrEqualTo(2e-6);
        if (!cut.Faces.IsEmpty)
            await Assert.That(planeEdges.All(cut.IsLaminaEdge)).IsTrue();
        if (key == "wire-touch")
            await Assert.That(cut.Shells.ToArray().Single().Vertex).IsEqualTo(new BrepVertexId(0));
        if (key == "wire-circle")
            await Assert.That(Math.Abs(cut.GetEdgeLength(new(0)) - Math.Tau)).IsLessThanOrEqualTo(2e-8);
        if (key.StartsWith("mixed-", StringComparison.Ordinal))
        {
            var shells = cut.Shells.ToArray();
            await Assert.That(shells.Count(shell => shell.Vertex.HasValue)).IsEqualTo(3);
            var wires = shells.SelectMany(shell => shell.WireEdges.ToArray()).ToArray();
            await Assert.That(wires.Length).IsEqualTo(1);
            await Assert.That(Math.Abs(cut.GetEdgeLength(wires[0]) - 2)).IsLessThanOrEqualTo(2e-8);
        }

        double Height(Point3d point) => point.OffsetFrom(plane.Origin).Dot(plane.Normal);
    }

    [Test]
    public async Task Should_preserve_the_original_and_inherit_face_attributes_on_an_open_cut()
    {
        var source = Box();
        var mass = new BrepFaceMassAttribute(3, .2);
        for (var i = 0; i < source.Faces.Length; i++)
            source = source.WithFaceMassAttribute(new(i), mass);
        var plane = new Plane3d(new(0, 0, 1.5), new(0, 0, 8));
        var cut = source.CutWithPlane(plane);
        await Assert.That(source.Faces.Length).IsEqualTo(6);
        await Assert.That(source.IsManifoldSolid).IsTrue();
        await Assert.That(cut.Faces.Length).IsEqualTo(5);
        await Assert.That(cut.Faces.ToArray().All(face => face.MassAttribute == mass)).IsTrue();
        await Assert.That(() => source.CutWithPlane(plane, new CancellationToken(canceled: true))).Throws<OperationCanceledException>();
        var observations = await ReadReference();
        await Assert.That(observations["zero-normal"].SequenceEqual([1d, 6d])).IsTrue();
        await Assert.That(() => source.CutWithPlane(default)).Throws<ArgumentException>();
        await Assert.That(observations["short-normal"].SequenceEqual([1d, 6d])).IsTrue();
        await Assert.That(() => source.CutWithPlane(new(default, new(1e-13, 0, 0)))).Throws<ArgumentException>();
    }

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);

    private static Brep LooseCube()
    {
        Vector3d[] normals = [new(1, 0, 0), new(-1, 0, 0), new(0, 1, 0), new(0, -1, 0), new(0, 0, 1), new(0, 0, -1)];
        return BrepStitcher.Compose(Array.ConvertAll(normals, normal =>
        {
            var frame = Frame3d.FromPlane(normal, 0).Translate(normal.Scale(5));
            return BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis),
                new Bounds2d(-5, -5, 5, 5));
        }));
    }

    private static Brep MixedBody(double height) => BrepStitcher.Compose([
        Box(),
        MakeWire(new LineSegment3d(new(4, 0, height - 2), new(4, 0, height + 2))),
        MakeWire(new LineSegment3d(new(5, 0, height), new(5, 0, height + 2))),
        MakeWire(new LineSegment3d(new(6, 0, height + 1), new(6, 0, height + 2))),
        PointShell(new(8, 0, height - 1)), PointShell(new(8, 0, height)), PointShell(new(8, 0, height + 1)),
    ]);

    private static Brep PointShell(Point3d point) => new([new(point)], [], [], [], [new(new(0), [], [], new(0))], [new(true, [new(0)])]);

    private static Brep Wire(string key)
    {
        ICurve3d curve = key switch
        {
            "wire-cross" => Segment(-2, 2),
            "wire-cross-reversed" => Segment(2, -2),
            "wire-negative" => Segment(-3, -1),
            "wire-positive" => Segment(1, 3),
            "wire-touch" => Segment(0, 2),
            "wire-coplanar" => Segment(0, 0),
            "wire-circle" => new Circle3d(Frame3d.Identity, 2),
            "wire-rational" => new BSplineCurve(2, [new(2, 0, 0), new(-4, 1, 0), new(2, 2, 0)], [2, 2, 2, 4, 4, 4], [1, 1.25, 1]),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        return MakeWire(curve);

        static LineSegment3d Segment(double a, double b) => new(new(a, 0, 0), new(b, 1, 0));
    }

    private static Brep MakeWire(ICurve3d curve)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        BrepVertex[] vertices = curve is Circle3d ? [new(curve.Evaluate(range.Min, SplineKnotSide.Right))] :
            [new(curve.Evaluate(range.Min, SplineKnotSide.Right)), new(curve.Evaluate(range.Max, SplineKnotSide.Left))];
        return new(vertices, [new(curve, range, new(0), new(vertices.Length - 1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);

    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("open_plane_cut", "TEDTOOLKIT_OPEN_PLANE_CUT_REFERENCE");
}
