using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CorneredSweepTests
{
    private const string Fixture = "cornered_sweep";
    private const string Reference = "TEDTOOLKIT_CORNERED_SWEEP_REFERENCE";
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Point3d FirstJoin = new(0, 0, 20);
    private static readonly Point3d ArcEnd = new(5, 0, 25);
    private static readonly Point3d LastJoin = new(20, 0, 25);
    private static readonly SweepStationPiece Bend = new(new SweepPathRotation(FirstJoin, new(5, 0, 20), Y, Math.PI / 2));

    [Test]
    [Arguments("square-right")]
    [Arguments("square-oblique")]
    [Arguments("circle-right")]
    [Arguments("scaled-right")]
    [Arguments("closed-square")]
    [Arguments("square-bend")]
    [Arguments("circle-bend")]
    public async Task Should_match_solidcore_topology_volume_and_miter_geometry(string name)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        var closed = name == "closed-square";
        var bent = name.EndsWith("-bend", StringComparison.Ordinal);
        var circular = name.StartsWith("circle-", StringComparison.Ordinal);
        var turn = name == "square-oblique" ? Math.PI / 3 : Math.PI / 2;
        var path = closed ? ClosedPath(onCorner: false) : bent ? BendPath() : Elbow(turn);
        var profile = closed ? Square(new(15, 0, 0), Y, Z) :
            circular ? [new Circle3d(Frame3d.Identity, 2)] : Square(default, X, Y);
        var result = BrepPrimitives.CreateCorneredSweep(profile, closed ? X : Z, path,
            new(EndScale: name == "scaled-right" ? 2 : 1));
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.Faces.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)native[3]);

        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(BrepConverter.ToRecord(result)))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepOperations.Measure(record, 1e-7).Volume).IsEqualTo(native[0]).Within(3e-5);

        for (var i = 0; i < (int)native[6]; i++)
        {
            var cursor = 7 + i * 3;
            Point3d point = new(native[cursor], native[cursor + 1], native[cursor + 2]);
            await Assert.That(result.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(point).Length)).IsLessThan(1e-8);
        }
        if (name == "circle-right")
        {
            var miter = result.Edges.ToArray().Single(edge => Enumerable.Range(0, 8).All(i =>
            {
                var offset = edge.Curve.Evaluate(edge.Interval.Evaluate(i / 8d)).OffsetFrom(FirstJoin);
                return Math.Abs(offset.Dot(X.Add(Z))) < 1e-8;
            }));
            var radii = Enumerable.Range(0, 64).Select(i =>
                miter.Curve.Evaluate(miter.Interval.Evaluate(i / 64d)).OffsetFrom(FirstJoin).Length).ToArray();
            await Assert.That(radii.Min()).IsEqualTo(2).Within(1e-8);
            await Assert.That(radii.Max()).IsEqualTo(2 * Math.Sqrt(2)).Within(1e-8);
        }
        if (name == "square-right")
        {
            var mesh = BrepTessellator.Tessellate(record, curvedEdgeSegments: 16);
            var observed = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(observed.OpenEdges).IsEqualTo(0);
            await Assert.That(observed.InvalidEdges).IsEqualTo(0);
            await Assert.That(observed.Volume).IsEqualTo(native[0]).Within(1e-7);
        }
    }

    [Test]
    [Arguments("refuse-twist")]
    [Arguments("refuse-arc-at-corner")]
    [Arguments("refuse-scaled-arc")]
    [Arguments("refuse-helix")]
    [Arguments("refuse-scaled-closed")]
    [Arguments("refuse-corner-at-closure")]
    public async Task Should_refuse_the_same_path_combinations_as_solidcore(string name)
    {
        var native = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        await Assert.That(native.Single()).IsEqualTo(0);
        var path = name switch
        {
            "refuse-arc-at-corner" => new([Line(default, FirstJoin), Bend, Line(ArcEnd, ArcEnd.Along(Y, 10))]),
            "refuse-scaled-arc" => BendPath(),
            "refuse-helix" => new([new(new SweepPathRotation(default, new(5, 0, 0), Z, Math.PI / 2), risePerRadian: 1)]),
            "refuse-scaled-closed" => ClosedPath(onCorner: false),
            "refuse-corner-at-closure" => ClosedPath(onCorner: true),
            _ => Elbow(Math.PI / 2),
        };
        var options = name switch
        {
            "refuse-twist" => new SweepStationOptions(TwistRadians: 1),
            "refuse-scaled-arc" or "refuse-scaled-closed" => new(EndScale: 2),
            _ => new(),
        };
        Action build = () => BrepPrimitives.CreateCorneredSweep(Square(default, X, Y), Z, path, options);
        await Assert.That(build).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_reject_a_closure_with_a_small_but_resolvable_tangent_break()
    {
        Point3d start = new(15, 0, 0);
        Point3d a = new(30, 0, 0), b = new(30, 30, 0), c = new(0, 30, 0), d = new(0, 1e-4, 0);
        var path = new SweepStationPath([Line(start, a), Line(a, b), Line(b, c), Line(c, d), Line(d, start)]);
        await Assert.That(path.IsClosed).IsTrue();
        Action build = () => BrepPrimitives.CreateCorneredSweep(Square(start, Y, Z), X, path);
        await Assert.That(build).Throws<NotSupportedException>().WithMessageMatching("*closing joint*");
    }

    private static SweepStationPath Elbow(double turn) =>
        new([Line(default, FirstJoin), Line(FirstJoin, FirstJoin.Along(new(Math.Sin(turn), 0, Math.Cos(turn)), 15))]);

    private static SweepStationPath BendPath() =>
        new([Line(default, FirstJoin), Bend, Line(ArcEnd, LastJoin), Line(LastJoin, LastJoin.Along(Y, 12))]);

    private static SweepStationPath ClosedPath(bool onCorner)
    {
        Point3d start = onCorner ? default : new(15, 0, 0);
        Point3d a = new(30, 0, 0), b = new(30, 30, 0), c = new(0, 30, 0);
        SweepStationPiece[] sides = [Line(start, a), Line(a, b), Line(b, c), Line(c, default), Line(default, start)];
        return new(sides.AsSpan(0, onCorner ? 4 : sides.Length));
    }

    private static SweepStationPiece Line(Point3d a, Point3d b) => new(new LineSegment3d(a, b));

    private static ICurve3d[] Square(Point3d center, Vector3d u, Vector3d v)
    {
        Point3d[] corners = [center.Along(u.Add(v), -1.5), center.Along(u.Subtract(v), 1.5),
            center.Along(u.Add(v), 1.5), center.Along(v.Subtract(u), 1.5)];
        return [.. corners.Select((corner, i) => new LineSegment3d(corner, corners[(i + 1) % corners.Length]))];
    }
}
