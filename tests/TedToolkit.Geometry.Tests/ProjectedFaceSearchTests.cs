namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectedFaceSearchTests
{
    private const double Tolerance = 1e-8;
    private static readonly PlaneProjection3d View = PlaneProjection3d.Parallel(default, new(0, 0, 1));

    [Test]
    [Arguments("wall")]
    [Arguments("sphere")]
    [Arguments("sphere-band")]
    public async Task Should_find_a_proved_witness_on_the_trimmed_face(string name)
    {
        var native = await Native();
        var row = native[name];
        var surface = ReadSpline(native[$"{name}-net"]);
        var body = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        var target = name == "wall" ? new Point3d(0, .1, 4) : new(.2, .3, 2);
        await Assert.That(body.TryFindFarthestProjectedPointOnFace(new(0), target, View, Tolerance,
            out var witness, out var maximum)).IsTrue();
        var uv = witness.SurfaceParameters;
        await Assert.That(uv.X).IsEqualTo(row[0]).Within(1e-7);
        await Assert.That(uv.Y).IsEqualTo(row[1]).Within(1e-7);
        await Assert.That(witness.Point.OffsetFrom(new(row[2], row[3], row[4])).Length).IsLessThan(1e-7);
        await Assert.That(witness.Point).IsEqualTo(surface.Evaluate(uv.X, uv.Y));
        await AssertCertificate(witness, maximum, target, row[5]);
        if (name == "wall")
        {
            await Assert.That(uv.X).IsEqualTo(.4).Within(1e-7);
            await Assert.That(uv.Y).IsEqualTo(1d);
        }
        if (name == "sphere-band")
            await Assert.That(uv.Y).IsEqualTo(surface.DomainV.Start);
    }

    [Test]
    [Arguments("body-forward", 1)]
    [Arguments("body-reversed", 0)]
    [Arguments("body-seam", 0)]
    public async Task Should_certify_each_face_against_the_global_incumbent(string name, int winner)
    {
        var native = await Native();
        var small = ReadSpline(native["sphere-net"]);
        var large = ReadSpline(native["larger-net"]);
        var (body, target) = name switch
        {
            "body-forward" => (BuildSheets(small, large), new Point3d(1e-6, 0, 2)),
            "body-reversed" => (BuildSheets(large, small), new Point3d(1e-6, 0, 2)),
            _ => (BuildSheets(small), new Point3d(.25, 0, 2)),
        };
        await Assert.That(body.TryFindFarthestProjectedPointOnFaces(target, View, Tolerance,
            out var witness, out var bounds)).IsTrue();
        await Assert.That(witness.Face.Index).IsEqualTo(winner);
        await AssertCertificate(witness.Location, bounds, target, native[name].Single());
        if (name == "body-seam")
        {
            await Assert.That(witness.Location.Point.X).IsEqualTo(-.5).Within(1e-8);
            await Assert.That(witness.Location.Point.Y).IsEqualTo(0d).Within(1e-8);
        }
    }

    [Test]
    public async Task Should_use_exact_corner_proofs_on_a_closed_box()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        await Assert.That(box.TryFindFarthestProjectedPointOnFaces(new(-1, -1, 2), View, Tolerance,
            out var point, out var bounds)).IsTrue();
        await Assert.That(point.Location.Point.X).IsEqualTo(1d);
        await Assert.That(point.Location.Point.Y).IsEqualTo(2d);
        await Assert.That(bounds.Contains(Math.Sqrt(13))).IsTrue();
        await Assert.That(bounds.Length).IsLessThan(1e-13);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_exclude_a_nonrectangular_face_proved_below_the_winner(bool reverseOrder)
    {
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        var offset = Frame3d.Identity.Translate(new(10, 0, 0));
        var rectangle = BrepPrimitives.CreatePlanarRectangle(offset, 1, 2);
        var face0 = reverseOrder ? rectangle : disk;
        var face1 = reverseOrder ? disk : rectangle;
        var uses = face1.Loops[0].Edges.ToArray();
        for (var index = 0; index < uses.Length; index++)
            uses[index] = uses[index] with { Edge = new(uses[index].Edge.Index + face0.Edges.Length) };
        var edges = face1.Edges.ToArray();
        for (var index = 0; index < edges.Length; index++)
        {
            var edge = edges[index];
            edges[index] = edge with
            {
                StartVertex = new BrepVertexId(edge.StartVertex!.Value.Index + face0.Vertices.Length),
                EndVertex = new BrepVertexId(edge.EndVertex!.Value.Index + face0.Vertices.Length),
            };
        }
        var body = new Brep([.. face0.Vertices, .. face1.Vertices], [.. face0.Edges, .. edges],
            [face0.Loops[0], new(uses)], [face0.Faces[0], face1.Faces[0].WithLoops([new(1)])],
            [new(new(0), [new(new(0), false), new(new(0), true)]), new(new(0), [new(new(1), false), new(new(1), true)])],
            [new(true, [new(0), new(1)])]);
        await Assert.That(body.TryFindFarthestProjectedPointOnFaces(default, View, Tolerance, out var hit, out var distance)).IsTrue();
        await Assert.That(hit.Face).IsEqualTo(new BrepFaceId(reverseOrder ? 0 : 1));
        await Assert.That(hit.Location.Point).IsEqualTo(new Point3d(11, 2, 0));
        await Assert.That(distance.Contains(Math.Sqrt(125))).IsTrue();
    }

    /// <summary>Finds the native circular boundary witness on a modeled affine disk.</summary>
    [Test]
    public async Task Should_find_the_farthest_projected_point_on_an_affine_disk()
    {
        var observations = await SolidCoreReference.ReadObservations("projected_wire_search", "TEDTOOLKIT_PROJECTED_WIRE_SEARCH_REFERENCE");
        var row = observations["circle"];
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity.Translate(new(0, 0, 2)), 2);
        var target = new Point3d(.25, 1, 12);
        await Assert.That(disk.TryFindFarthestProjectedPointOnFace(new(0), target, View, Tolerance,
            out var point, out var distance)).IsTrue();
        await Assert.That(disk.TryFindFarthestProjectedPointOnFaces(target, View, Tolerance,
            out var facePoint, out var faceDistance)).IsTrue();
        await Assert.That(facePoint.Face).IsEqualTo(new BrepFaceId(0));
        await Assert.That(facePoint.Location).IsEqualTo(point);
        await Assert.That(faceDistance).IsEqualTo(distance);
        await Assert.That(point.Point.OffsetFrom(new(row[1], row[2], row[3])).Length).IsLessThan(1e-7);
        var uv = point.SurfaceParameters;
        await Assert.That(point.Point).IsEqualTo(disk.Faces[0].Surface.Evaluate(uv.X, uv.Y));
        await AssertCertificate(point, distance, target, row[4]);
    }

    /// <summary>Keeps an outer boundary maximum feasible on a planar face containing a hole.</summary>
    [Test]
    public async Task Should_certify_the_boundary_maximum_on_a_holed_planar_face()
    {
        Point3d a = new(0, 0, 0), b = new(4, 0, 0), c = new(4, 3, 0), d = new(0, 3, 0);
        var hole = new Circle3d(Frame3d.Identity.Translate(new(1, 1, 0)), .25);
        var body = BrepPrimitives.CreatePlanarFaces([new LineSegment3d(a, b), new LineSegment3d(b, c),
            new LineSegment3d(c, d), new LineSegment3d(d, a), hole]);
        await Assert.That(body.Faces[0].Loops.Length).IsEqualTo(2);
        var target = new Point3d(-1, -2, 7);
        await Assert.That(body.TryFindFarthestProjectedPointOnFace(new(0), target, View, Tolerance,
            out var point, out var distance)).IsTrue();
        await Assert.That(point.Point.OffsetFrom(c).Length).IsLessThan(1e-10);
        await AssertCertificate(point, distance, target, Math.Sqrt(50));
    }

    [Test]
    public async Task Should_refuse_unproved_accuracy_or_projection()
    {
        var native = await Native();
        var wall = BrepPrimitives.CreateRectangularSplineSheet(ReadSpline(native["wall-net"]), null);
        var target = new Point3d(0, .1, 4);
        await Assert.That(wall.TryFindFarthestProjectedPointOnFace(new(0), target, View, 0, out _, out _)).IsFalse();
        var oblique = PlaneProjection3d.Parallel(default, new(0, 0, 1), new(1, 0, 0));
        await Assert.That(wall.TryFindFarthestProjectedPointOnFaces(target, oblique, Tolerance, out _, out _)).IsFalse();
        await Assert.That(() => wall.TryFindFarthestProjectedPointOnFaces(target, View, Tolerance, out _, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task AssertCertificate(BrepFacePoint witness, ParameterInterval bounds, Point3d target, double native)
    {
        var measured = double.Hypot(witness.Point.X - target.X, witness.Point.Y - target.Y);
        await Assert.That(measured).IsEqualTo(native).Within(Tolerance);
        await Assert.That(bounds.Min).IsLessThanOrEqualTo(measured);
        await Assert.That(bounds.Max).IsGreaterThanOrEqualTo(native);
        await Assert.That(bounds.Length).IsLessThanOrEqualTo(Tolerance);
    }

    private static BSplineSurface ReadSpline(double[] row)
    {
        var degreeU = (int)row[0];
        var degreeV = (int)row[1];
        var countU = (int)row[2];
        var countV = (int)row[3];
        var start = 4 + countU + countV;
        var points = new Point3d[(row.Length - start) / 4];
        var weights = new double[points.Length];
        for (var index = 0; index < points.Length; index++)
        {
            var at = start + 4 * index;
            var w = weights[index] = row[at + 3];
            points[index] = new(row[at] / w, row[at + 1] / w, row[at + 2] / w);
        }
        return new(degreeU, degreeV, points, row.AsSpan(4, countU), row.AsSpan(4 + countU, countV), weights);
    }

    private static Brep BuildSheets(params BSplineSurface[] surfaces)
    {
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new BrepLoop[surfaces.Length];
        var faces = new BrepFace[surfaces.Length];
        var shells = new BrepShell[surfaces.Length];
        for (var index = 0; index < surfaces.Length; index++)
        {
            var sheet = BrepPrimitives.CreateRectangularSplineSheet(surfaces[index], null);
            var use = sheet.Loops[0].Edges.ToArray();
            var edgeOffset = edges.Count;
            var vertexOffset = vertices.Count;
            foreach (var edge in sheet.Edges)
            {
                edges.Add(edge with
                {
                    StartVertex = new BrepVertexId(vertexOffset + edge.StartVertex!.Value.Index),
                    EndVertex = new BrepVertexId(vertexOffset + edge.EndVertex!.Value.Index),
                });
            }
            for (var i = 0; i < use.Length; i++)
                use[i] = use[i] with { Edge = new(edgeOffset + use[i].Edge.Index) };
            vertices.AddRange(sheet.Vertices.ToArray());
            loops[index] = new(use);
            faces[index] = sheet.Faces[0].WithLoops([new(index)]);
            shells[index] = new(new(0), [new(new(index), false), new(new(index), true)]);
        }
        return new(vertices.ToArray(), edges.ToArray(), loops, faces, shells,
            [new(true, Enumerable.Range(0, shells.Length).Select(i => new BrepShellId(i)).ToArray())]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("projected_face_search", "TEDTOOLKIT_PROJECTED_FACE_SEARCH_REFERENCE");
}
