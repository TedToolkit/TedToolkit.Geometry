namespace TedToolkit.Geometry.Tests;

internal sealed class SweepPathQueryTests
{
    private const double Quarter = Math.PI / 2;
    private const double Gap = 1e-9;
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);
    private static readonly Point3d A = default;
    private static readonly Point3d B = new(3, 4, 0);
    private static readonly Point3d C = new(6, 8, 0);

    [Test]
    [Arguments("quarter")]
    [Arguments("reversed")]
    [Arguments("full")]
    [Arguments("small-angle")]
    [Arguments("oblique")]
    [Arguments("start-axis")]
    [Arguments("end-axis")]
    [Arguments("zero-axis")]
    public async Task Should_construct_arcs_from_projected_point_directions(string name)
    {
        var center = new Point3d(1, 2, 3);
        var start = new Point3d(5, 2, 6);
        var end = new Point3d(1, 11, -2);
        var axis = name switch
        {
            "quarter" => new Vector3d(0, 0, 5),
            "reversed" => new Vector3d(0, 0, -1),
            "oblique" => new Vector3d(1, 2, 3),
            "zero-axis" => default,
            _ => Z,
        };
        if (name == "start-axis")
            start = new(1, 2, 4);
        end = name switch
        {
            "full" => new(2, 2, -2),
            "small-angle" => new(2, 2 + 5e-10, 3),
            "end-axis" => new(1, 2, 4),
            _ => end,
        };
        var ok = CircularArc3d.TryCreateFromProjectedPoints(center, axis, start, end, out var arc);
        await AssertArc(await ReadRow("project-" + name), ok, arc);
    }

    [Test]
    [Arguments("single")]
    [Arguments("chain")]
    [Arguments("back")]
    [Arguments("bent")]
    [Arguments("bent-loose")]
    [Arguments("apart")]
    [Arguments("gap-boundary")]
    [Arguments("length-boundary")]
    [Arguments("short")]
    [Arguments("off-line-boundary")]
    [Arguments("empty")]
    public async Task Should_classify_straight_sweep_paths(string name)
    {
        var ab = new LineSegment3d(A, B);
        var bc = new LineSegment3d(B, C);
        var (lines, gap, length) = name switch
        {
            "single" => (new[] { ab }, Gap, 1e-12),
            "chain" => (new[] { ab, bc }, Gap, 1e-12),
            "back" => (new[] { ab, bc, new(C, B) }, Gap, 1e-12),
            "bent" or "bent-loose" => (new[] { ab, bc, new(C, new(9, 12, .005)) }, name == "bent" ? Gap : .01, 1e-12),
            "apart" => (new[] { ab, new(new(3, 4, 1e-6), C) }, Gap, 1e-12),
            "gap-boundary" => (new[] { bc, new(new(7, 8, 0), new(10, 12, 0)) }, 1, 1e-12),
            "length-boundary" => (new[] { ab }, Gap, 5),
            "short" => (new[] { ab }, Gap, 5.5),
            "off-line-boundary" => (new LineSegment3d[] { new(A, new(1, Gap, 0)), new(new(1, Gap, 0), new(2, 0, 0)) }, Gap, 1e-12),
            "empty" => (Array.Empty<LineSegment3d>(), Gap, 1e-12),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var result = SweepPathQueries.ClassifyStraight(lines, gap, length);
        var row = await ReadRow("straight-" + name);
        await AssertPathDecision(row, result);
        if (result.Geometry is { } geometry)
        {
            await Assert.That(geometry.Start).IsEqualTo(lines[0].Start);
            await Assert.That(geometry.End).IsEqualTo(lines[^1].End);
            var chord = geometry.End.OffsetFrom(geometry.Start);
            await Assert.That(chord.Length).IsEqualTo(row[4]).Within(1e-12);
            await Assert.That(chord.Scale(1 / chord.Length).Subtract(new(row[1], row[2], row[3])).Length).IsLessThan(1e-13);
        }
    }

    [Test]
    [Arguments("inside")]
    [Arguments("outside")]
    [Arguments("boundary")]
    public async Task Should_compare_consecutive_curve_endpoints(string name)
    {
        var from = name == "inside" ? B : C;
        var second = new LineSegment3d(from, new(9, 12, 0));
        var tolerance = name == "boundary" ? 5 : Gap;
        var first = new LineSegment3d(A, B).ToBSplineCurve();
        var result = SweepPathQueries.CompareEndToStart(first, second, tolerance);
        await Assert.That(result).IsEqualTo((ToleranceVerdict)(await ReadRow("meets-" + name))[0]);
    }

    [Test]
    [Arguments("same")]
    [Arguments("shifted")]
    [Arguments("flipped")]
    [Arguments("raised")]
    [Arguments("larger")]
    [Arguments("tilted")]
    [Arguments("undecided")]
    public async Task Should_compare_oriented_circles_and_reference_directions(string name)
    {
        var first = MakeArc(0, Quarter);
        var other = name switch
        {
            "shifted" => MakeArc(0, Quarter, reference: Y),
            "flipped" => MakeArc(0, Quarter, axis: new(0, 0, -1)),
            "larger" => MakeArc(0, Quarter, radius: 2.125),
            "raised" or "tilted" => MakeSecond(name),
            _ => first,
        };
        var tolerance = name == "larger" ? .125 : name == "undecided" ? 1e-15 : Gap;
        var result = first.CompareSupportingCircle(other, tolerance);
        var row = await ReadRow("agreement-" + name);
        await Assert.That(result.Circle).IsEqualTo((ToleranceVerdict)row[0]);
        await Assert.That(result.Frame).IsEqualTo((ToleranceVerdict)row[1]);
    }

    [Test]
    [Arguments("inside")]
    [Arguments("uncertain")]
    [Arguments("outside")]
    public async Task Should_include_angular_uncertainty_in_point_comparisons(string name)
    {
        var point = new Point3d(2, 0, name == "outside" ? 1e-3 : 0);
        var uncertainty = name == "uncertain" ? 1e-6 : 0;
        var result = MakeArc(0, Quarter).ComparePointAtAngle(point, 0, uncertainty, uncertainty > 0 ? uncertainty : Gap);
        await Assert.That(result).IsEqualTo((ToleranceVerdict)(await ReadRow("angle-" + name))[0]);
    }

    [Test]
    [Arguments("open")]
    [Arguments("reframed")]
    [Arguments("full")]
    [Arguments("twice")]
    [Arguments("raised")]
    [Arguments("tilted")]
    [Arguments("gap")]
    [Arguments("boundary")]
    [Arguments("empty")]
    public async Task Should_classify_circular_sweep_paths(string name)
    {
        var result = SweepPathQueries.ClassifyCircular(ReadArcs(name), name == "boundary" ? 1e-15 : Gap);
        var row = await ReadRow("circular-" + name);
        await AssertPathDecision(row, result);
        if (result.Geometry is { } path)
        {
            await Assert.That(path.AngleRadians).IsEqualTo(row[1]).Within(1e-13);
            await Assert.That(path.Center.OffsetFrom(new(row[2], row[3], row[4])).Length).IsLessThan(1e-13);
            await Assert.That(path.Axis.Subtract(new(row[5], row[6], row[7])).Length).IsLessThan(1e-13);
        }
    }

    [Test]
    [Arguments("open", "reframed", CircularArcJoinMode.Open)]
    [Arguments("frame", "full", CircularArcJoinMode.ClosedAtFrameStart)]
    [Arguments("longest", "full", CircularArcJoinMode.ClosedAtLongestMidpoint)]
    [Arguments("tie", "tie", CircularArcJoinMode.ClosedAtLongestMidpoint)]
    [Arguments("twice", "twice", CircularArcJoinMode.ClosedAtFrameStart)]
    [Arguments("raised", "raised", CircularArcJoinMode.Open)]
    [Arguments("gap", "gap", CircularArcJoinMode.Open)]
    [Arguments("wrong-closure", "reframed", CircularArcJoinMode.ClosedAtFrameStart)]
    [Arguments("undecided", "boundary", CircularArcJoinMode.Open)]
    [Arguments("empty", "empty", CircularArcJoinMode.Open)]
    public async Task Should_join_arc_runs_and_choose_the_requested_seam(string name, string pieces, CircularArcJoinMode mode)
    {
        var ok = CircularArc3d.TryJoin(ReadArcs(pieces), mode, name == "undecided" ? 1e-15 : Gap, out var arc);
        await AssertArc(await ReadRow("join-" + name), ok, arc);
    }

    [Test]
    public async Task Should_refuse_invalid_tolerances_and_a_degenerate_arc_or_line()
    {
        Action bad = () => SweepPathQueries.ClassifyStraight([new(A, B)], double.NaN);
        await Assert.That(bad).Throws<ArgumentOutOfRangeException>();
        Action negative = () => SweepPathQueries.ClassifyCircular([MakeArc(0, Quarter)], -1);
        await Assert.That(negative).Throws<ArgumentOutOfRangeException>();
        await Assert.That(SweepPathQueries.ClassifyStraight([new(B, B)]).Verdict).IsEqualTo(ToleranceVerdict.No);
        await Assert.That(SweepPathQueries.ClassifyCircular([default]).Verdict).IsEqualTo(ToleranceVerdict.No);
    }

    private static CircularArc3d[] ReadArcs(string name)
    {
        var first = MakeArc(0, Quarter);
        return name switch
        {
            "open" => [first, MakeArc(Quarter, 3 * Quarter)],
            "reframed" => [first, MakeArc(0, Quarter, reference: Y)],
            "full" => [first, MakeArc(Quarter, 3 * Quarter), MakeArc(3 * Quarter, Math.Tau)],
            "tie" => [first, MakeArc(0, Quarter, reference: Y), MakeArc(Math.PI, 3 * Quarter), MakeArc(3 * Quarter, Math.Tau)],
            "twice" => [MakeArc(0, Math.Tau), MakeArc(0, Math.Tau)],
            "raised" or "tilted" => [first, MakeSecond(name)],
            "gap" => [first, MakeArc(Quarter + .001, Math.PI)],
            "boundary" => [first],
            "empty" => [],
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static CircularArc3d MakeSecond(string name) => name == "raised"
        ? MakeArc(0, Quarter, reference: Y, center: new(0, 0, 1e-5))
        : MakeArc(0, Quarter, axis: new(1e-6, 0, 1), reference: Y);

    private static CircularArc3d MakeArc(double start, double end, Vector3d? axis = null, Vector3d? reference = null,
        Point3d center = default, double radius = 2) =>
        CircularArc3d.TryCreateFromAxis(center, axis ?? Z, reference ?? X, radius, start, end, out var arc)
            ? arc : throw new InvalidOperationException("The test arc is invalid.");

    private static async Task AssertArc(double[] row, bool ok, CircularArc3d arc)
    {
        await Assert.That(ok).IsEqualTo(row[0] == 1);
        if (!ok)
            return;
        await Assert.That(arc.Circle.Radius).IsEqualTo(row[1]).Within(1e-13);
        await Assert.That(arc.StartAngleRadians).IsEqualTo(row[2]).Within(1e-13);
        await Assert.That(arc.EndAngleRadians).IsEqualTo(row[3]).Within(1e-13);
        var parameters = new[] { arc.StartAngleRadians, (arc.StartAngleRadians + arc.EndAngleRadians) / 2, arc.EndAngleRadians };
        for (var i = 0; i < parameters.Length; i++)
        {
            var offset = 4 + 3 * i;
            var native = new Point3d(row[offset], row[offset + 1], row[offset + 2]);
            await Assert.That(arc.Circle.Evaluate(parameters[i]).OffsetFrom(native).Length).IsLessThan(1e-12);
        }
        var read = arc.TryGetDirectionAngle(new(1, -5, 1), out var angle);
        await Assert.That(read).IsTrue();
        await Assert.That(angle).IsEqualTo(row[^1]).Within(1e-13);
    }

    private static async Task AssertPathDecision<T>(double[] row, SweepPathResult<T> result) where T : struct
    {
        await Assert.That(result.Verdict).IsEqualTo((ToleranceVerdict)row[0]);
        await Assert.That(result.Geometry.HasValue).IsEqualTo(row[0] == 1);
        var expected = row[0] == 0 ? new SweepPathDoubt((int)row[1], (SweepPathCheck)row[2]) : (SweepPathDoubt?)null;
        await Assert.That(result.Doubt).IsEqualTo(expected);
    }

    private static async Task<double[]> ReadRow(string name) => (await CurvatureSampleReference.Read())["sweep-path-" + name];
}
