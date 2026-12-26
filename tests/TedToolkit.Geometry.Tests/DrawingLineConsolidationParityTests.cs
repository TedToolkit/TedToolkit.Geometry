using Piece = TedToolkit.Geometry.PlanarCurvePiece;

namespace TedToolkit.Geometry.Tests;

// cad-geom/src/endpoint_incidence.rs and SolidCraft crates/doc/src/project_order.rs.
internal sealed class DrawingLineConsolidationParityTests
{
    private const double Epsilon = 2.2204460492503131e-16;

    [Test]
    public async Task Should_count_labels_once_across_cells_without_transitive_clustering()
    {
        var index = new EndpointIncidence2(1);
        index.Add(7, new(-.5, 0), new(-.5, 0));
        index.Add(8, new(.5, 0), new(.5, 0));
        index.Add(9, new(1.5, 0), new(1.5, 0));
        await Assert.That(index.DegreeTwo(new(-.5, 0)) == (7, 8)).IsTrue();
        await Assert.That(index.DegreeTwo(new(.5, 0))).IsNull();
        await Assert.That(index.DegreeTwo(new(10, 0))).IsNull();
        await Assert.That(index.DegreeTwo(new(-1.5, 0))).IsNull();

        var diagonal = new EndpointIncidence2(1);
        diagonal.Add(1, default, default);
        diagonal.Add(2, new(.5, 0), new(.5, 0));
        diagonal.Add(3, new(.9, .9), new(.9, .9));
        await Assert.That(diagonal.DegreeTwo(default) == (1, 2)).IsTrue();

        var tiny = new EndpointIncidence2(1e-200);
        tiny.Add(1, default, default);
        tiny.Add(2, new(.8e-200, .8e-200), new(.8e-200, .8e-200));
        await Assert.That(tiny.DegreeTwo(default)).IsNull();
    }

    [Test]
    public async Task Should_walk_from_both_ends_and_preserve_the_first_members_direction_and_place()
    {
        var circle = new Piece.Circle(default, 10);
        var pin = new Piece.Point(new(1, 0));
        var periodic = new Piece.Spline(2, [], [new(2, 0), new(2, 1), new(3, 1)], []) { IsPeriodic = true };
        var merged = DrawingLineConsolidation.MergeFamilyLines([circle, Line(2, 1), pin, Line(3, 2), periodic, Line(0, 1)]);
        await Assert.That(merged.SequenceEqual(new Piece[] { circle, Line(3, 0), pin, periodic })).IsTrue();

        var adjacent = DrawingLineConsolidation.MergeFamilyLines([Line(0, 1 - 32 * Epsilon), Line(1 + 32 * Epsilon, 2)]);
        await Assert.That(adjacent.Single()).IsEqualTo(Line(0, 2));
        var inclusive = DrawingLineConsolidation.MergeFamilyLines([Line(-1, 0), Line(512 * Epsilon, 1)]);
        await Assert.That(inclusive.Single()).IsEqualTo(Line(-1, 1));
    }

    [Test]
    public async Task Should_preserve_corners_branches_arcs_gaps_and_retracing()
    {
        Piece[][] families =
        [
            [Line(0, 1), Line(1, .5)],
            [Line(0, 1), new Piece.Segment(new ProfileLine(new(1, 0), new(2, 1e-8)))],
            [Line(0, 1), Line(1, 2), new Piece.Segment(new ProfileLine(new(1, 0), new(1, 1)))],
            [Line(0, 1), Line(1, 2), new Piece.Segment(new ProfileConic(new(1, 0), new(2, 1), new(3, 1), .5))],
            [Line(0, 1), Line(1, 2), new Piece.Spline(2, [], [new(1, 0), new(2, 1), new(3, 1)], []) { UsesFitPoints = true }],
            [Line(0, 1), new Piece.Arc(new(1, 1), new(1, 0), new(2, 1))],
            [Line(0, 1), Line(1.00001, 2)],
            [Line(-1, 0), Line(Math.BitIncrement(512 * Epsilon), 1)],
            [Line(0, 1e-9), Line(1e-9, 1)],
            [Line(0, 1), Line(1, 1)],
        ];
        foreach (var family in families)
            await Assert.That(DrawingLineConsolidation.MergeFamilyLines(family).SequenceEqual(family)).IsTrue();
    }

    [Test]
    public async Task Should_restore_the_600_pockets_with_every_side_split()
    {
        var pieces = new List<Piece>();
        var expected = new List<Piece>();
        Square(-2, -2, 130);
        for (var i = 0; i < 600; i++)
            Square(i % 30 * 4, i / 30 * 4, 2);

        var actual = DrawingLineConsolidation.MergeFamilyLines([.. pieces]);
        await Assert.That(actual.Length).IsEqualTo(2404);
        await Assert.That(actual.SequenceEqual(expected)).IsTrue();

        void Square(double x, double y, double size)
        {
            Point2d[] corners = [new(x, y), new(x + size, y), new(x + size, y + size), new(x, y + size)];
            for (var i = 0; i < corners.Length; i++)
            {
                var start = corners[i];
                var end = corners[(i + 1) % corners.Length];
                var middle = new Point2d((start.X + end.X) * .5, (start.Y + end.Y) * .5);
                pieces.Add(new Piece.Segment(new ProfileLine(start, middle)));
                pieces.Add(new Piece.Segment(new ProfileLine(middle, end)));
                expected.Add(new Piece.Segment(new ProfileLine(start, end)));
            }
        }
    }

    // cad-geom/src/vector.rs::directions_aligned, query/edge_turn.rs:604 and
    // SolidCraft crates/engine/src/cmd/component_extract.rs:297–308, MIN_COS = 0.5.
    [Test]
    public async Task Should_preserve_the_inclusive_signed_face_and_unsigned_axis_thresholds()
    {
        const double minimumCosine = .5;
        var axis = new Vector3d(1, 0, 0);
        var normal = new Vector3d(.5, Math.Sqrt(.75), 0);
        var reversed = new Vector3d(-.5, -Math.Sqrt(.75), 0);
        await Assert.That(axis.Dot(normal) >= minimumCosine).IsTrue();
        await Assert.That(axis.Dot(reversed) >= minimumCosine).IsFalse();
        await Assert.That(Math.Abs(axis.Dot(reversed)) >= minimumCosine).IsTrue();
        var outside = normal with { X = Math.BitDecrement(.5) };
        await Assert.That(Math.Abs(axis.Dot(outside)) >= minimumCosine).IsFalse();
    }

    private static Piece Line(double start, double end) =>
        new Piece.Segment(new ProfileLine(new(start, 0), new(end, 0)));
}
