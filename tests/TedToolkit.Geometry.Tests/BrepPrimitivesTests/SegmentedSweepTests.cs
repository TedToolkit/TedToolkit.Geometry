using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SegmentedSweepTests
{
    private static readonly Point3d Joint = new(4, 0, 0);
    private static readonly Point3d AfterTurn = new(6, 2, 0);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("disc-cap", true)]
    [Arguments("disc-open", false)]
    [Arguments("disc-three", true)]
    [Arguments("disc-spatial", true)]
    [Arguments("short-edge", false)]
    [Arguments("rectangle", true)]
    [Arguments("annulus", true)]
    [Arguments("shifted", true)]
    [Arguments("open-section", false)]
    public async Task Should_create_the_same_sewn_sweep_as_solidcore(string name, bool cap)
    {
        var profile = Section(name);
        var segments = Segments(name);
        var native = (await CurvatureSampleReference.Read())["sweep-body-" + name];
        var (record, placements) = BrepOperations.SweepSegmented(profile, segments, cap);
        var result = BrepConverter.ToKernel(record, validateTopology: true);

        await Assert.That(result.IsManifoldSolid).IsEqualTo(cap);
        await Assert.That(result.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.Regions.Length).IsEqualTo((int)native[3]);
        var uses = new int[result.Edges.Length];
        foreach (var face in result.Faces.ToArray())
            foreach (var loop in face.Loops.ToArray())
                foreach (var use in result.GetLoop(loop).Edges.ToArray())
                    uses[use.Edge.Index]++;
        await Assert.That(uses.Count(count => count == 1)).IsEqualTo((int)native[4]);
        await Assert.That(uses.All(count => count is 1 or 2)).IsTrue();
        var shortEdges = result.Edges.ToArray().Count(edge =>
            edge.StartVertex is { } start && edge.EndVertex is { } end &&
            result.GetVertex(start).Point.OffsetFrom(result.GetVertex(end).Point).Length is > 1e-8 and < .0002);
        await Assert.That(shortEdges).IsEqualTo((int)native[5]);
        await Assert.That(result.Faces.ToArray().Count(face => face.Surface.IsPlanar())).IsEqualTo((int)native[6]);

        var measurements = BrepOperations.Measure(record, 1e-7);
        await Assert.That(measurements.SurfaceArea).IsEqualTo(native[7]).Within(2e-5);
        await Assert.That(measurements.Volume).IsEqualTo(native[8]).Within(2e-5);
        var bounds = result.GetBounds(BrepBoundsMode.Tight);
        await Assert.That(bounds.Min.OffsetFrom(new(native[9], native[10], native[11])).Length).IsLessThan(3e-6);
        await Assert.That(bounds.Max.OffsetFrom(new(native[12], native[13], native[14])).Length).IsLessThan(3e-6);

        var pathEnd = name switch
        {
            "disc-three" or "shifted" => new Point3d(6, 3, 0),
            "disc-spatial" => new(6, 4, 2),
            _ => AfterTurn,
        };
        await Assert.That(placements.End.Transform(default(Point3d)).OffsetFrom(pathEnd).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_preserve_a_welded_annular_sweep_during_tessellation()
    {
        var (record, _) = BrepOperations.SweepSegmented(Section("annulus"), Segments("annulus"));
        var mesh = BrepTessellator.Tessellate(record, curvedEdgeSegments: 48);
        var observed = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).Distinct().Count()).IsEqualTo(record.Faces.Length);
        await Assert.That(observed.OpenEdges).IsEqualTo(0);
        await Assert.That(observed.InvalidEdges).IsEqualTo(0);
        await Assert.That(observed.Euler).IsEqualTo(0);
        await Assert.That(observed.Volume).IsEqualTo(Math.PI * (.25 - .0625) * (4 + Math.PI)).Within(.04);
    }

    [Test]
    public async Task Should_refuse_a_kink_and_caps_for_an_open_section()
    {
        var start = new SweepPathSegment(new LineSegment3d(default, Joint));
        var next = new SweepPathSegment(new LineSegment3d(Joint, new(4, 1, 0)));
        Action kink = () => BrepOperations.SweepSegmented(Section("disc-cap"), [start, next]);
        await Assert.That(kink).Throws<ArgumentException>();
        Action cap = () => BrepOperations.SweepSegmented(Section("open-section"), Segments("open-section"));
        await Assert.That(cap).Throws<ArgumentException>();
    }

    private static SweepPathSegment[] Segments(string name)
    {
        var first = new SweepPathSegment(new LineSegment3d(default, Joint));
        var turn = new SweepPathSegment(new SweepPathRotation(Joint, new(4, 2, 0), Z, Math.PI / 2));
        return name switch
        {
            "disc-three" or "shifted" => [first, turn, new(new LineSegment3d(AfterTurn, new(6, 3, 0)))],
            "disc-spatial" => [first, turn, new(new SweepPathRotation(AfterTurn, new(6, 2, 2), X, Math.PI / 2))],
            _ => [first, turn],
        };
    }

    private static CurveRecord[] Section(string name)
    {
        var disc = new CircleRecord(default, new(0, 1, 0), new(0, 0, 1), .5);
        return name switch
        {
            "short-edge" => Polygon([default, new(0, 1, 0), new(0, 1, 1), new(0, .00017, 1), new(0, 0, 1)]),
            "rectangle" => Polygon([new(0, -.5, -.25), new(0, .5, -.25), new(0, .5, .25), new(0, -.5, .25)]),
            "annulus" => [disc, disc with { Radius = .25 }],
            "shifted" => [disc with { Center = new(0, .25, .1), Radius = .375 }],
            "open-section" => [new SegmentRecord(new(0, 0, -.5), new(0, 0, .5))],
            _ => [disc],
        };
    }

    private static CurveRecord[] Polygon(ReadOnlySpan<Coordinate3> vertices)
    {
        var curves = new CurveRecord[vertices.Length];
        for (var i = 0; i < curves.Length; i++)
            curves[i] = new SegmentRecord(vertices[i], vertices[(i + 1) % vertices.Length]);
        return curves;
    }
}
