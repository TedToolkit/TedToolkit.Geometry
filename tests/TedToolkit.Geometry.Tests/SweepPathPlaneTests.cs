using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SweepPathPlaneTests
{
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Vector3d Down = new(0, 0, -1);
    private static readonly Point3d A = default;
    private static readonly Point3d B = new(10, 0, 0);
    private static readonly Point3d C = new(10, 8, 0);

    [Test]
    [Arguments("line-turn")]
    [Arguments("twisted-lines")]
    [Arguments("straight")]
    [Arguments("first-arc")]
    [Arguments("arc-overrides-turn")]
    [Arguments("perpendicular-axes")]
    [Arguments("flat-span")]
    [Arguments("bulging-span")]
    [Arguments("angular-inside")]
    [Arguments("angular-outside")]
    [Arguments("empty")]
    [Arguments("tiny-line")]
    [Arguments("zero-line")]
    [Arguments("unprojected")]
    [Arguments("nan")]
    public async Task Should_match_the_native_piece_query(string key)
    {
        var ab = Line(A, B);
        var bc = Line(B, C);
        var negativeArc = Arc(new(0, 0, -3));
        var invalid = new Vector3d(double.NaN, double.NaN, double.NaN);
        SweepPathPlanePiece[] path = key switch
        {
            "line-turn" => [ab, bc],
            "twisted-lines" => [ab, bc, Line(C, new(10, 8, 6))],
            "straight" => [Line(A, new(0, 0, 10))],
            "first-arc" => [negativeArc],
            "arc-overrides-turn" => [ab, bc, negativeArc, Arc(Z)],
            "perpendicular-axes" => [Arc(Z), Arc(Y)],
            "flat-span" => [ab, SweepPathPlanePiece.FromBezier(B, [B, new(12, 4, 0), C], [Y])],
            "bulging-span" => [ab, SweepPathPlanePiece.FromBezier(B, [B, new(12, 4, 3), C], [Y])],
            "angular-inside" => [Arc(Z), Line(A, new(1, 0, .5e-6))],
            "angular-outside" => [Arc(Z), Line(A, new(1, 0, 2e-6))],
            "empty" => [],
            "tiny-line" => [Line(A, new(1e-9, 0, 0))],
            "zero-line" => [Line(A, A)],
            "unprojected" => [SweepPathPlanePiece.FromBezier(A, [], [X])],
            "nan" => [SweepPathPlanePiece.FromArc(invalid, [invalid])],
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var found = SweepPathQueries.TryFitPlaneNormal(path, out var normal);
        await Compare(key, found, normal);

        static SweepPathPlanePiece Line(Point3d a, Point3d b) =>
            b.OffsetFrom(a).TryGetLengthAndDirection(out var length, out var unit) && length > 1e-9
                ? SweepPathPlanePiece.FromLine([unit, unit]) : SweepPathPlanePiece.FromLine([]);

        static SweepPathPlanePiece Arc(Vector3d axis) => SweepPathPlanePiece.FromArc(axis, [X, Y]);
    }

    [Test]
    [Arguments("line-turn")]
    [Arguments("twisted-lines")]
    [Arguments("straight")]
    [Arguments("arc-overrides-turn")]
    [Arguments("perpendicular-axes")]
    [Arguments("flat-span")]
    [Arguments("bulging-span")]
    [Arguments("angular-inside")]
    [Arguments("angular-outside")]
    [Arguments("empty")]
    [Arguments("tiny-line")]
    public async Task Should_match_native_through_curve_and_record_entry_points(string key)
    {
        var ab = new LineSegment3d(A, B);
        var bc = new LineSegment3d(B, C);
        var positiveArc = ArcOn(Frame3d.Identity);
        var negativeArc = ArcOn(Frame3d.FromPlane(Down, 0));
        ICurve3d[] path = key switch
        {
            "line-turn" => [ab, bc],
            "twisted-lines" => [ab, bc, new LineSegment3d(C, new(10, 8, 6))],
            "straight" => [new LineSegment3d(A, new(0, 0, 10))],
            "arc-overrides-turn" => [ab, bc, negativeArc, positiveArc],
            "perpendicular-axes" => [positiveArc, ArcOn(Frame3d.FromPlane(Y, 0))],
            "flat-span" or "bulging-span" => [ab, new BSplineCurve(2,
                [B, new(12, 4, key == "flat-span" ? 0 : 3), C], [0, 0, 0, 1, 1, 1], [1, 2, 1])],
            "angular-inside" => [positiveArc, new LineSegment3d(A, new(1, 0, .5e-6))],
            "angular-outside" => [positiveArc, new LineSegment3d(A, new(1, 0, 2e-6))],
            "empty" => [],
            "tiny-line" => [new LineSegment3d(A, new(1e-9, 0, 0))],
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var found = SweepPathQueries.TryGetPlaneNormal(path, out var normal);
        await Compare(key, found, normal);
        var records = Array.ConvertAll(path, curve => new PlacedProfileCurveRecord(
            CurveConverter.ToRecord(curve is CircularArc3d arc ? arc.Circle : curve), new(curve.DomainStart, curve.DomainEnd)));
        var fromRecord = BrepOperations.TryGetSweepPathPlaneNormal(records, out var recordNormal);
        await Compare(key, fromRecord, recordNormal);
    }

    [Test]
    public async Task Should_keep_the_first_arc_direction_after_composite_reversal_and_clipping()
    {
        var ab = new LineSegment3d(A, B);
        var arc = ArcOn(Frame3d.Identity);
        var chain = new CompositeCurve3d([new(ab), new(arc, Reversed: true)]);
        var slice = new MappedParameterCurve3d(chain, new(.5, 1 + Math.PI / 4), new(7, 8), reversed: false);
        var found = SweepPathQueries.TryGetPlaneNormal([slice], out var normal);
        await Compare("first-arc", found, normal);
        var reversed = new NormalizedCurveSpan(slice, 1, 0);
        await Assert.That(SweepPathQueries.TryGetPlaneNormal([reversed], out var reversedNormal)).IsTrue();
        await Assert.That(reversedNormal).IsEqualTo(Z);
    }

    [Test]
    public async Task Should_use_the_clipped_line_length_for_the_native_direction_threshold()
    {
        var line = new LineSegment3d(A, B);
        var shortSlice = new MappedParameterCurve3d(line, new(.25, .25 + 1e-11), new(10, 20), reversed: false);
        var found = SweepPathQueries.TryGetPlaneNormal([shortSlice], out var normal);
        await Compare("tiny-line", found, normal);
    }

    [Test]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(-1e-6)]
    [Arguments(Math.PI)]
    public async Task Should_reject_invalid_angular_tolerances(double tolerance)
    {
        await Assert.That(() => SweepPathQueries.TryFitPlaneNormal([], out _, tolerance)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SweepPathQueries.TryGetPlaneNormal([], out _, tolerance)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.TryGetSweepPathPlaneNormal([], out _, tolerance)).Throws<ArgumentOutOfRangeException>();
    }

    private static CircularArc3d ArcOn(Frame3d frame) => new(new(frame, 2), 0, Math.PI / 2);

    private static async Task Compare(string key, bool found, Vector3d normal)
    {
        var observations = await SolidCoreReference.ReadObservations("path_plane", "TEDTOOLKIT_PATH_PLANE_REFERENCE");
        var expected = observations[key];
        await Assert.That(found).IsEqualTo(expected.Length != 0);
        if (!found)
        {
            await Assert.That(normal).IsEqualTo(default(Vector3d));
            return;
        }
        await Assert.That(normal.X).IsEqualTo(expected[0]).Within(1e-14);
        await Assert.That(normal.Y).IsEqualTo(expected[1]).Within(1e-14);
        await Assert.That(normal.Z).IsEqualTo(expected[2]).Within(1e-14);
    }
}
