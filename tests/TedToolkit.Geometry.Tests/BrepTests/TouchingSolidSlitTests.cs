using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class TouchingSolidSlitTests
{
    private const string ReferenceVariable = "TEDTOOLKIT_TANGENT_SOLID_SLITS_REFERENCE";

    /// <summary>Matches the native material operations at a line of contact and at a clear gap.</summary>
    [Test]
    [Arguments("right-union", BrepBooleanOperation.Union, false)]
    [Arguments("right-reverse", BrepBooleanOperation.Union, true)]
    [Arguments("right-intersection", BrepBooleanOperation.Intersection, false)]
    [Arguments("right-box-difference", BrepBooleanOperation.Difference, false)]
    [Arguments("right-post-difference", BrepBooleanOperation.Difference, true)]
    [Arguments("left-union", BrepBooleanOperation.Union, false)]
    [Arguments("side-union", BrepBooleanOperation.Union, false)]
    [Arguments("gap-union", BrepBooleanOperation.Union, false)]
    public async Task Should_match_native_material_on_touching_faces(string name, BrepBooleanOperation operation, bool reverse)
    {
        var offset = name.Split('-')[0] switch
        {
            "left" => new Vector3d(-2.5, 5, 2),
            "side" => new Vector3d(5, 12.5, 2),
            "gap" => new Vector3d(12.51, 5, 2),
            _ => new Vector3d(12.5, 5, 2),
        };
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var post = BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(offset), 2.5, 6);
        var left = BrepConverter.ToRecordWithRadialUses(reverse ? post : cube);
        var right = BrepConverter.ToRecordWithRadialUses(reverse ? cube : post);
        var record = BrepOperations.Boolean(left, right, operation);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = (await SolidCoreReference.ReadObservations("tangent_solid_slits", ReferenceVariable))[name];
        await HealingTopologyCases.CompareNumbers(Describe(body), expected[..8], name);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[8]).Within(1e-6);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[9]).Within(1e-6);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(ReferenceEquals(body, body.RemoveTouchingSolidSlitLoops())).IsTrue();
        if (name == "right-union")
        {
            var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.03));
            var topology = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That((topology.OpenEdges, topology.InvalidEdges, topology.Euler)).IsEqualTo((0, 0, 4));
        }
    }

    /// <summary>Direct cleanup detaches only complete retraces whose edges still bound another face.</summary>
    [Test]
    [Arguments("single", true)]
    [Arguments("chain", true)]
    [Arguments("isolated", false)]
    [Arguments("partial", false)]
    public async Task Should_keep_shared_edges_and_split_only_after_a_removal(string name, bool remove)
    {
        var source = MakeSheets(name);
        var result = source.RemoveTouchingSolidSlitLoops();
        var native = (await SolidCoreReference.ReadObservations("tangent_solid_slits", ReferenceVariable))[$"direct-{name}"];
        var edgeUses = Enumerable.Range(0, result.Edges.Length).Sum(i => result.GetRadialEdgeUses(new(i)).Length);
        await HealingTopologyCases.CompareNumbers([.. Describe(result), ReferenceEquals(source, result) ? 0 : 1,
            result.Faces[0].Loops.Length, edgeUses], native, name);
        await Assert.That(ReferenceEquals(source, result)).IsEqualTo(!remove);
        await Assert.That(result.Vertices.SequenceEqual(source.Vertices)).IsTrue();
        await Assert.That(result.Edges.SequenceEqual(source.Edges)).IsTrue();
        await Assert.That(source.Faces[0].Loops.Length).IsEqualTo(2);
        await Assert.That(ReferenceEquals(result, result.RemoveTouchingSolidSlitLoops())).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var edited = BrepOperations.RemoveTouchingSolidSlitLoops(record);
        await Assert.That(ReferenceEquals(record, edited)).IsEqualTo(!remove);
        if (remove)
        {
            edited.ValidateTopology(requireMatchingTrimParameters: true);
            var body = BrepConverter.ToKernel(edited, validateTopology: true);
            await Assert.That(body.CheckTopology()).IsEmpty();
            await HealingTopologyCases.CompareNumbers(Describe(body), native[..8], "portable cleanup");
        }
    }

    [Test]
    public async Task Should_cancel_before_changing_shells()
    {
        var source = MakeSheets("chain");
        await Assert.That(() => source.RemoveTouchingSolidSlitLoops(new(canceled: true))).Throws<OperationCanceledException>();
    }

    private static double[] Describe(Brep body)
    {
        var (solids, voids) = body.GetMaterialCensus();
        var maxLoops = body.Faces.IsEmpty ? 0 : body.Faces.ToArray().Max(face => face.Loops.Length);
        return [body.Regions.Length, body.Shells.Length, body.Faces.Length, body.Edges.Length, body.Vertices.Length, maxLoops, solids, voids];
    }

    private static Brep MakeSheets(string name)
    {
        Point3d[] points = [new(0, 0, 0), new(4, 0, 0), new(4, 4, 0), new(0, 4, 0), new(1, 1, 0),
            new(2, 1, 0), new(3, 1, 0), new(3, 1, 2), new(1, 1, 2)];
        var links = new List<(int A, int B)> { (0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 8), (8, 4) };
        int[] wallEdges = [4, 5, 6, 7, 8];
        if (name == "isolated")
        {
            links.Insert(4, (4, 5));
            wallEdges = [5, 6, 7, 8, 9];
        }
        if (name == "partial")
        {
            links.Insert(5, (5, 6));
            wallEdges = [4, 6, 7, 8, 9];
        }
        int[] slit = name is "single" or "isolated" ? [4] : [4, 5];
        var vertices = points.Select(point => new BrepVertex(point)).ToArray();
        var edges = links.Select(link => new BrepEdge(new LineSegment3d(points[link.A], points[link.B]), new(0, 1), new(link.A), new(link.B))).ToArray();
        BrepLoop[] loops =
        [
            new(Enumerable.Range(0, 4).Select(edge => Use(edge, false, false)).ToArray()),
            new(slit.Select(edge => Use(edge, false, false)).Concat(slit.Reverse().Select(edge => Use(edge, true, false))).ToArray()),
            new(wallEdges.Select(edge => Use(edge, false, true)).ToArray()),
        ];
        var flat = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var wall = new PlanarSurface3d(new(1, 1, 0), new(1, 0, 0), new(0, 0, 1));
        return new(vertices, edges, loops, [new(flat, new(0, 0, 4, 4), [new(0), new(1)]), new(wall, new(0, 0, 2, 2), [new(2)])],
            [new(new(0), [new(new(0), false), new(new(0), true), new(new(1), false), new(new(1), true)])], [new(true, [new(0)])]);

        BrepEdgeUse Use(int index, bool reverse, bool vertical)
        {
            var (a, b) = links[index];
            var trim = new LineSegment3d(Plane(points[a]), Plane(points[b])).ToBSplineCurve(new(0, 1));
            return new(new(index), reverse, trim);

            Point3d Plane(Point3d point) => vertical ? new(point.X - 1, point.Z, 0) : new(point.X, point.Y, 0);
        }
    }
}
