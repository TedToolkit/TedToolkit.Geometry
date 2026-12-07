namespace TedToolkit.Geometry.Tests;

internal sealed class SweepProfileQueryTests
{
    private const double Gap = 1e-9;
    private const double Quarter = Math.PI / 2;
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Point3d Joint = new(4, 0, 0);
    private static readonly Point3d Center = new(4, 2, 0);
    private static readonly Point3d ArcEnd = new(6, 2, 0);
    private static readonly LineSegment3d First = new(default, Joint);
    private static readonly LineSegment3d After = new(ArcEnd, new(6, 3, 0));

    [Test]
    [Arguments("tangent")]
    [Arguments("three")]
    [Arguments("elevated")]
    [Arguments("kink")]
    [Arguments("apart")]
    [Arguments("gap-boundary")]
    [Arguments("turn-boundary")]
    [Arguments("length-boundary")]
    [Arguments("negative")]
    [Arguments("zero-turn")]
    [Arguments("wide")]
    [Arguments("axis-zero")]
    [Arguments("back")]
    [Arguments("empty")]
    public async Task Should_certify_adjacent_segments_and_their_lengths(string name)
    {
        var first = new SweepPathSegment(First);
        var quarter = Rotation(Z, Quarter);
        var segments = name switch
        {
            "tangent" => new[] { first, quarter },
            "three" => new[] { first, quarter, new SweepPathSegment(After) },
            "elevated" => new[] { Segment(new(0, 0, 3), new(4, 0, 3)), Rotation(new(0, 0, 5), Quarter, 3) },
            "kink" => new[] { first, Segment(Joint, new(4, 4, 0)) },
            "apart" or "gap-boundary" => new[] { first, Segment(new(5, 0, 0), new(9, 0, 0)) },
            "turn-boundary" => new[] { first, Segment(Joint, new(8, 0, 0)) },
            "length-boundary" => new[] { first },
            "negative" => new[] { first, Rotation(Z, -Quarter) },
            "zero-turn" => new[] { first, Rotation(Z, 0) },
            "wide" => new[] { first, Rotation(Z, Math.Tau + 1e-6) },
            "axis-zero" => new[] { first, Rotation(default, Quarter) },
            "back" => new[] { first, Rotation(new(0, 0, -1), Quarter) },
            "empty" => Array.Empty<SweepPathSegment>(),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var (verdict, doubt) = SweepPathQueries.CheckSegmentJoins(segments, name == "gap-boundary" ? 1 : Gap,
            name == "turn-boundary" ? 0 : 1e-12, name == "length-boundary" ? 4 : 1e-12);
        var row = await ReadRow("joins-" + name);
        await AssertDecision(row, verdict, doubt);
        if (verdict == ToleranceVerdict.Yes)
            await AssertSegments(row, segments);
    }

    [Test]
    [Arguments("open")]
    [Arguments("three")]
    [Arguments("back")]
    [Arguments("closed")]
    [Arguments("single")]
    [Arguments("open-boundary")]
    [Arguments("too-near")]
    [Arguments("turn-boundary")]
    [Arguments("unsupported")]
    public async Task Should_classify_open_analytic_segmented_paths(string name)
    {
        var quarter = Arc(0, Quarter);
        ICurve3d[] pieces = name switch
        {
            "open" or "open-boundary" or "too-near" or "turn-boundary" => [First, quarter],
            "three" => [First, quarter, After],
            "back" => [First, Arc(0, Quarter, reverse: true)],
            "closed" => [Arc(0, Math.PI), Arc(Math.PI, Math.Tau)],
            "single" => [First],
            "unsupported" => [First, Spline(0)],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var closure = name switch { "open-boundary" => Math.Sqrt(40), "too-near" => 7, _ => 1e-6 };
        var result = SweepPathQueries.ClassifySegmented(pieces, turnTolerance: name == "turn-boundary" ? 0 : 1e-12, closureTolerance: closure);
        var row = await ReadRow("segments-" + name);
        await AssertDecision(row, result.Verdict, result.Doubt);
        await Assert.That(result.Geometry.HasValue).IsEqualTo(row[0] == 1);
        if (result.Geometry is { } actual)
            await AssertSegments(row, actual);
    }

    [Test]
    [Arguments("square")]
    [Arguments("open")]
    [Arguments("circle")]
    [Arguments("gap-boundary")]
    [Arguments("empty")]
    public async Task Should_certify_endpoint_closure_for_ordered_curves(string name)
    {
        var square = Square(0);
        ICurve3d[] pieces = name switch
        {
            "square" => square,
            "open" => square[..3],
            "circle" => [ProfileCircle()],
            "gap-boundary" => [.. square[..3], new LineSegment3d(new(0, 2, 0), new(.125, 0, 0))],
            "empty" => [],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var result = SweepPathQueries.CompareClosedLoop(pieces, name == "gap-boundary" ? .125 : Gap);
        await Assert.That(result).IsEqualTo((ToleranceVerdict)(await ReadRow("loop-" + name))[0]);
    }

    [Test]
    [Arguments("square")]
    [Arguments("edge-on")]
    [Arguments("warped-loose")]
    [Arguments("warped-tight")]
    [Arguments("circle")]
    [Arguments("rational")]
    [Arguments("signed")]
    [Arguments("control-outside")]
    [Arguments("empty")]
    public async Task Should_certify_perpendicularity_over_the_entire_profile_hull(string name)
    {
        ICurve3d[] profile = name switch
        {
            "square" or "edge-on" => Square(0),
            "warped-loose" or "warped-tight" => Square(1e-8),
            "circle" => [ProfileCircle()],
            "rational" => [RationalSpline(Math.Sqrt(.5))],
            "signed" => [RationalSpline(-.25)],
            "control-outside" => [Spline(1e-3)],
            "empty" => [],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var tolerance = name switch { "warped-loose" => 1e-8, "warped-tight" => 1e-10, "control-outside" => 1e-4, _ => Gap };
        var direction = name is "edge-on" or "circle" ? X : new Vector3d(0, 0, 5);
        var result = CurvePlanarity.CompareProfilePerpendicular(profile, direction, tolerance);
        await Assert.That(result).IsEqualTo((ToleranceVerdict)(await ReadRow("plane-" + name))[0]);
    }

    [Test]
    [Arguments("above")]
    [Arguments("close")]
    [Arguments("outside-footprint")]
    [Arguments("warped-retained")]
    [Arguments("warped-away")]
    [Arguments("circle")]
    [Arguments("rational")]
    [Arguments("linear")]
    public async Task Should_certify_the_profile_slab_with_its_hull_width(string name)
    {
        var flat = Square(0);
        var (profile, point) = name switch
        {
            "above" => (flat, new Point3d(1, 1, 3)),
            "close" => (flat, new Point3d(1, 1, 1e-9)),
            "outside-footprint" => (flat, new Point3d(5, 7, 0)),
            "warped-retained" => (Square(1e-8), new Point3d(1, 1, 1e-9)),
            "warped-away" => (Square(1e-8), new Point3d(1, 1, 1e-3)),
            "circle" => (new ICurve3d[] { ProfileCircle() }, new Point3d(1.5, 2, 3)),
            "rational" => (new ICurve3d[] { RationalSpline(Math.Sqrt(.5)) }, new Point3d(2, 2, 3)),
            "linear" => (flat[..1], new Point3d(1, 1, 3)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var result = CurvePlanarity.ComparePointOutsideProfileSlab(profile, point);
        var row = await ReadRow("slab-" + name);
        // Rust reports a construction error for a profile with no computable normal.
        await Assert.That(result).IsEqualTo(row[0] == 3 ? ToleranceVerdict.No : (ToleranceVerdict)row[0]);
    }

    [Test]
    [Arguments("line")]
    [Arguments("turn")]
    [Arguments("oblique")]
    [Arguments("axis-zero")]
    [Arguments("mixed-before")]
    [Arguments("mixed-inside")]
    [Arguments("mixed-three")]
    [Arguments("mixed-backwards")]
    public async Task Should_transport_profiles_by_rigid_motions_at_half_length_and_the_ends(string name)
    {
        var shortJoint = new Point3d(1, 0, 0);
        SweepPathSegment[] segments = name switch
        {
            "line" => [Segment(new(1, 2, 3), new(1, 8, 11))],
            "turn" => [new(new SweepPathRotation(default, new(1, 0, 0), new(0, 0, 3), Math.PI))],
            "oblique" => [new(new SweepPathRotation(new(3, -3, 3), new(1, -2, 3), new(1, 2, 2), Quarter))],
            "axis-zero" => [Rotation(default, Quarter)],
            "mixed-before" => [new(First), Rotation(Z, Quarter)],
            "mixed-inside" => [Segment(default, shortJoint), new(new SweepPathRotation(shortJoint, new(1, 2, 0), Z, Quarter))],
            "mixed-three" => [new(First), Rotation(Z, Quarter), new(After)],
            "mixed-backwards" => [new(First), Rotation(Z, -Quarter)],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var row = await ReadRow("placement-" + name);
        if (row[0] == 0)
        {
            Action invalid = () => SweepPathQueries.CreatePlacements(segments);
            await Assert.That(invalid).Throws<ArgumentException>();
            return;
        }

        var result = SweepPathQueries.CreatePlacements(segments);
        await Assert.That(result.Start).IsEqualTo(Transform3d.Identity);
        var stations = new[] { result.Start, result.Middle, result.End };
        var offset = 1;
        foreach (var station in stations)
        {
            foreach (var v in new[] { station.Origin.OffsetFrom(default), station.XAxis, station.YAxis, station.ZAxis })
            {
                var native = new Vector3d(row[offset], row[offset + 1], row[offset + 2]);
                await Assert.That(v.Subtract(native).Length).IsLessThan(1e-12);
                offset += 3;
            }
            await Assert.That(station.XAxis.Cross(station.YAxis).Subtract(station.ZAxis).Length).IsLessThan(1e-13);
        }
        await Assert.That(offset).IsEqualTo(row.Length);
    }

    [Test]
    public async Task Should_validate_profile_arguments_and_preserve_undecided_joint_order()
    {
        Action bad = () => CurvePlanarity.CompareProfilePerpendicular(Square(0), default);
        await Assert.That(bad).Throws<ArgumentException>();
        Action empty = () => CurvePlanarity.ComparePointOutsideProfileSlab([], default);
        await Assert.That(empty).Throws<ArgumentException>();

        SweepPathSegment[] path = [new(First), Segment(new(5, 0, 0), new(9, 0, 0)), Segment(new(12, 0, 0), new(14, 0, 0))];
        var result = SweepPathQueries.CheckSegmentJoins(path, gapTolerance: 1);
        await Assert.That(result.Verdict).IsEqualTo(ToleranceVerdict.No);
        await Assert.That(result.Doubt).IsNull();
    }

    [Test]
    public async Task Should_keep_a_zero_tolerance_plane_proof_undecided_after_underflow()
    {
        ICurve3d[] line = [new LineSegment3d(default, new(0, double.Epsilon, 0))];
        var result = CurvePlanarity.CompareProfilePerpendicular(line, new(1, .1, 0), 0);
        await Assert.That(result).IsEqualTo(ToleranceVerdict.Undecided);
    }

    private static SweepPathSegment Segment(Point3d start, Point3d end) => new(new LineSegment3d(start, end));

    private static SweepPathSegment Rotation(Vector3d axis, double angle, double elevation = 0) =>
        new(new SweepPathRotation(new(4, 0, elevation), Center, axis, angle));

    private static CircularArc3d Arc(double start, double end, bool reverse = false) =>
        CircularArc3d.TryCreateFromAxis(Center, reverse ? new(0, 0, -1) : Z, new(0, -1, 0), 2, start, end, out var arc)
            ? arc : throw new InvalidOperationException("The test arc is invalid.");

    private static Circle3d ProfileCircle() =>
        Frame3d.TryCreateFromStep(new(1, 2, 3), X, new(0, 1, 0), out var frame)
            ? new(frame, 2) : throw new InvalidOperationException("The test frame is invalid.");

    private static ICurve3d[] Square(double height) =>
    [
        new LineSegment3d(default, new(2, 0, 0)),
        new LineSegment3d(new(2, 0, 0), new(2, 2, height)),
        new LineSegment3d(new(2, 2, height), new(0, 2, 0)),
        new LineSegment3d(new(0, 2, 0), default),
    ];

    private static BSplineCurve Spline(double height) => new(2, [default, new(2, 4, height), new(4, 0, 0)], [0, 0, 0, 1, 1, 1]);

    private static HomogeneousBSplineCurve RationalSpline(double weight) =>
        new(2, [new(default, 1), new(new(2, 4, 0), weight), new(new(4, 0, 0), 1)], [0, 0, 0, 1, 1, 1]);

    private static async Task AssertDecision(double[] row, ToleranceVerdict verdict, SweepPathDoubt? doubt)
    {
        await Assert.That(verdict).IsEqualTo((ToleranceVerdict)row[0]);
        var expected = row[0] == 0 ? new SweepPathDoubt((int)row[1], (SweepPathCheck)row[2]) : (SweepPathDoubt?)null;
        await Assert.That(doubt).IsEqualTo(expected);
    }

    private static async Task AssertSegments(double[] row, IReadOnlyList<SweepPathSegment> segments)
    {
        await Assert.That(segments.Count).IsEqualTo((int)row[1]);
        for (var i = 0; i < segments.Count; i++)
        {
            var actual = segments[i];
            var offset = 2 + 4 * i;
            var start = actual.Line?.Start ?? actual.Rotation!.Value.Start;
            var native = new Point3d(row[offset], row[offset + 1], row[offset + 2]);
            await Assert.That(start.OffsetFrom(native).Length).IsLessThan(1e-12);
            var read = actual.TryGetLength(out var length);
            await Assert.That(read).IsTrue();
            await Assert.That(length).IsEqualTo(row[offset + 3]).Within(1e-12);
        }
    }

    private static async Task<double[]> ReadRow(string name) => (await CurvatureSampleReference.Read())["sweep-profile-" + name];
}
