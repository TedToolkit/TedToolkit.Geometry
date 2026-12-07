using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class GeometricQueryTests
{
    [Test]
    [Arguments("parallel", 0d, 1d, 0d)]
    [Arguments("diagonal", 1d, 1d, 0d)]
    [Arguments("sloped", 1d, 1d, 5d)]
    [Arguments("half", 1d, 0d, 0d)]
    [Arguments("flipped", -1d, -1d, -5d)]
    [Arguments("along", 0d, 0d, 1d)]
    [Arguments("side", 0d, 0d, 1d)]
    [Arguments("bad", double.NaN, 0d, 0d)]
    [Arguments("zero", 0d, 0d, 0d)]
    [Arguments("oblique", 1d, 0d, 3d)]
    [Arguments("almost-axis", 5e-10, 0d, 1d)]
    public async Task Should_measure_a_member_turn_and_check_side_admissibility(string name, double x, double y, double z)
    {
        var reference = (await ReadNative())[$"turn-{name}"];
        var axis = name == "oblique" ? new Coordinate3(1, 1, 1) : new(0, 0, 1);
        var normal = name == "oblique" ? new Coordinate3(2, -2, 0) : name == "side" ? axis : new(1, 0, 0);
        var line = new Coordinate3(x, y, z);
        var status = MemberOperations.GetParallelTurn(axis, normal, line, out var turn);
        await Assert.That((int)status).IsEqualTo((int)reference[0]);
        await Assert.That(turn).IsEqualTo(reference[1]).Within(1e-12);
        var success = MemberOrientation.TryMeasureParallelTurn(Vector(axis), Vector(normal), Vector(line), out var measure);
        await Assert.That(success).IsEqualTo(reference[2] == 1);
        if (success)
        {
            await Assert.That(measure.Turn).IsEqualTo(reference[3]).Within(1e-12);
            await Assert.That(measure.NormalAlongAxis).IsEqualTo(reference[4]).Within(1e-12);
            await Assert.That(measure.LineOffAxis).IsEqualTo(reference[5]).Within(1e-12);
        }
        if (status == ParallelTurnStatus.Success)
        {
            _ = Vector(axis).TryGetLengthAndDirection(out _, out var unit);
            var face = Vector(normal);
            var rotated = face.Scale(Math.Cos(turn)).Add(unit.Cross(face).Scale(Math.Sin(turn)));
            await Assert.That(rotated.Dot(Vector(line))).IsEqualTo(0d).Within(1e-12);
        }

        static Vector3d Vector(Coordinate3 a) => new(a.X, a.Y, a.Z);
    }

    [Test]
    public async Task Should_measure_the_direction_when_a_vector_length_overflows()
    {
        var status = MemberOperations.GetParallelTurn(new(0, 0, double.MaxValue), new(1e280, 0, 0),
            new(double.MaxValue, double.MaxValue, 0), out var turn);
        await Assert.That(status).IsEqualTo(ParallelTurnStatus.Success);
        await Assert.That(turn).IsEqualTo(-Math.PI / 4).Within(1e-14);
    }

    [Test]
    [Arguments("touch", 2d, 3d)]
    [Arguments("contained", 6d, 0d)]
    [Arguments("below", 0d, 0d)]
    [Arguments("equal", 1e-7, 2e-7)]
    [Arguments("near", 1e-7, 1e-7)]
    [Arguments("apart", 1e-7, 1e-7)]
    [Arguments("invalid", -1d, 3d)]
    [Arguments("nan", 3d, 3d)]
    public async Task Should_merge_tolerance_balls_at_the_retained_vertex(string name, double tolerance, double otherTolerance)
    {
        var reference = (await ReadNative())[$"meet-{name}"];
        var a = name switch
        {
            "equal" => new Coordinate3(3, 4, 0),
            "nan" => new Coordinate3(double.NaN, 0, 0),
            _ => default,
        };
        var b = name switch
        {
            "near" => new Coordinate3(1.5e-7, 0, 0),
            "apart" => new Coordinate3(2.1e-7, 0, 0),
            _ => new Coordinate3(3, 4, 0),
        };
        if (name == "below")
            tolerance = Math.BitDecrement(5d);
        var found = VertexOperations.TryGetMergedTolerance(a, b, tolerance, otherTolerance, out var joined);
        await Assert.That(found).IsEqualTo(reference[0] == 1);
        await Assert.That(joined).IsEqualTo(reference[1]);
        var reversed = VertexOperations.TryGetMergedTolerance(b, a, otherTolerance, tolerance, out var joinedAtB);
        await Assert.That(reversed).IsEqualTo(found);
        if (found)
        {
            var gap = new Point3d(a.X, a.Y, a.Z).OffsetFrom(new(b.X, b.Y, b.Z)).Length;
            await Assert.That(joined).IsEqualTo(Math.Max(tolerance, gap + otherTolerance));
            await Assert.That(joinedAtB).IsEqualTo(Math.Max(otherTolerance, gap + tolerance));
        }
    }

    [Test]
    public async Task Should_distinguish_overlapping_and_disjoint_balls_when_both_comparison_terms_overflow()
    {
        var limit = double.MaxValue;
        var a = new Point3d(limit, 0, 0);
        var b = new Point3d(-limit, 0, 0);
        await Assert.That(a.TryGetMergedTolerance(b, limit * .75, limit * .75, out _)).IsFalse();
        await Assert.That(a.TryGetMergedTolerance(b, limit, limit, out var joined)).IsTrue();
        await Assert.That(joined).IsEqualTo(double.PositiveInfinity);
    }

    [Test]
    [Arguments("wave", 1e-6)]
    [Arguments("twisted", 1e-6)]
    [Arguments("loose", 2d)]
    [Arguments("slight", 1e-6)]
    [Arguments("collinear", 1e-6)]
    [Arguments("point", 1e-6)]
    [Arguments("circle", 1e-9)]
    [Arguments("ellipse", 1e-9)]
    [Arguments("rational", 1e-6)]
    [Arguments("bad-weight", 1e-6)]
    [Arguments("overflow", 1e-6)]
    [Arguments("empty", 1e-6)]
    public async Task Should_certify_entire_curve_hulls_against_the_common_plane(string name, double tolerance)
    {
        var reference = (await ReadNative())[$"plane-{name}"];
        var records = PlaneFixture(name);
        var curves = records.Select(CurveConverter.ToKernel).ToArray();
        if (name == "overflow")
        {
            await Assert.That(reference[0]).IsEqualTo(2);
            await Assert.That(() => CurvePlanarity.TryGetPlane(curves, tolerance, out _)).Throws<ArithmeticException>();
            await Assert.That(() => CurveOperations.TryGetPlane(records, out _)).Throws<ArithmeticException>();
            return;
        }
        if (name is "empty" or "bad-weight")
        {
            await Assert.That(reference[0]).IsEqualTo(2);
            await Assert.That(() => CurvePlanarity.TryGetPlane(curves, tolerance, out _)).Throws<ArgumentException>();
            await Assert.That(() => CurveOperations.TryGetPlane(records, out _)).Throws<ArgumentException>();
            return;
        }

        var found = CurvePlanarity.TryGetPlane(curves, tolerance, out var certificate);
        await Assert.That(found).IsEqualTo(reference[0] == 1);
        await Assert.That(CurveOperations.TryGetPlane(records, out _)).IsEqualTo(reference[1] == 1);
        if (!found)
            return;
        var plane = certificate.Plane;
        await Assert.That(plane.Origin.OffsetFrom(new(reference[2], reference[3], reference[4])).Length).IsLessThan(1e-12);
        await Assert.That(plane.Normal.Cross(new(reference[5], reference[6], reference[7])).Length).IsLessThan(1e-12);
        await Assert.That(plane.Normal.Length).IsEqualTo(1d).Within(2e-15);
        await Assert.That(certificate.MaximumDeviation).IsLessThanOrEqualTo(reference[8] + 1e-13);
        await Assert.That(certificate.MaximumDeviation).IsLessThanOrEqualTo(tolerance);
        foreach (var curve in curves)
        for (var sample = 0; sample <= 24; sample++)
        {
            var point = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, sample / 24d));
            var gap = Math.Abs(point.OffsetFrom(plane.Origin).Dot(plane.Normal)) / plane.Normal.Length;
            await Assert.That(gap).IsLessThanOrEqualTo(certificate.MaximumDeviation + 1e-13);
        }
    }

    private static CurveRecord[] PlaneFixture(string name)
    {
        var s = Math.Sqrt(.5);
        var center = new Coordinate3(1, 2, 3);
        var x = new Coordinate3(s, s, 0);
        var y = new Coordinate3(-.5, .5, s);
        return name switch
        {
            "wave" => [Cubic(new(0, 0, 5), new(10, 4, 5), new(20, -3, 5), new(30, 2, 5)),
                new SegmentRecord(new(30, 2, 5), new(0, 0, 5))],
            "twisted" or "loose" => [Cubic(default, new(10, 0, 0), new(10, 10, 0), new(0, 10, 1))],
            "slight" => [Cubic(default, new(10, 0, 0), new(10, 10, 0), new(0, 10, 1e-8))],
            "collinear" => [new SegmentRecord(default, new(1, 1, 1)), new PolylineRecord([new(2, 2, 2), new(5, 5, 5)])],
            "point" => [new SegmentRecord(center, center)],
            "circle" => [new CircleRecord(center, x, y, 4)],
            "ellipse" => [new EllipseRecord(center, x, y, 4, 2)],
            "rational" => [new HomogeneousSplineCurveRecord(2, [new(new(0, 0, 3), 1), new(new(5, 2, 6), 2),
                new(new(4, 0, 1.5), .5)], [0, 0, 0, 1, 1, 1])],
            "bad-weight" => [new HomogeneousSplineCurveRecord(1, [new(default, 1), new(new(1, 0, 0), -1)], [0, 0, 1, 1])],
            "overflow" => [new PolylineRecord([default, new(1e200, 0, 0), new(0, 1e200, 0)])],
            "empty" => [],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };

        static SplineCurveRecord Cubic(Coordinate3 a, Coordinate3 b, Coordinate3 c, Coordinate3 d) =>
            new(3, [a, b, c, d], [0, 0, 0, 0, 1, 1, 1, 1], []);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
