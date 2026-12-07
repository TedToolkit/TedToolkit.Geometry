using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarGeometryTests;

internal sealed class PlanarShapePlacementTests
{
    /// <summary>Places the endpoints of a line with one fused multiply-add per coordinate.</summary>
    [Test]
    public async Task Should_place_a_line_without_an_intermediate_product_overflow()
    {
        var line = new PlanarPathShapeRecord.Line(new(1e308, 1), new(1e308, 2));
        var expected = new PlanarPathShapeRecord.Line(new(1e308, -4), new(1e308, -2));

        await Assert.That(PlanarExportOperations.TransformShape(line, 2, new(-1e308, -6))).IsEqualTo(expected);
    }

    /// <summary>Retains authored coincident points and refuses new coincidences between adjacent stored points.</summary>
    [Test]
    public async Task Should_refuse_new_coincidences_in_lines_and_spline_controls()
    {
        var line = new PlanarPathShapeRecord.Line(default, new(1, 0));
        var coincident = line with { End = line.Start };
        var spline = RationalSpline() with { Controls = [default, new(1, 0), new(0, 1)] };
        var repeated = spline with { Controls = [default, default, new(0, 1)] };
        var shift = new Coordinate2(1e300, 0);

        await Assert.That(() => PlanarExportOperations.TransformShape(line, 1, shift)).Throws<PlanarPathExportException>();
        await Assert.That(() => PlanarExportOperations.TransformShape(spline, 1, shift)).Throws<PlanarPathExportException>();
        await Assert.That(PlanarExportOperations.TransformShape(coincident, 1, shift))
            .IsEqualTo(new PlanarPathShapeRecord.Line(shift, shift));
        var placed = (PlanarPathShapeRecord.Spline)PlanarExportOperations.TransformShape(repeated, 1, shift);
        await Assert.That(placed.Controls[0]).IsEqualTo(placed.Controls[1]);
        await Assert.That(placed.Controls[2]).IsEqualTo(new Coordinate2(1e300, 1));
    }

    /// <summary>Admits a placed circular support with a finite enclosure and refuses a disappearing radius.</summary>
    [Test]
    public async Task Should_check_a_circle_enclosure_after_placement()
    {
        var circle = new PlanarPathShapeRecord.Circle(new(double.MaxValue, 0), 1);
        await Assert.That(PlanarExportOperations.TryGetCircleBounds(circle.Center, circle.Radius, out _)).IsFalse();

        var placed = PlanarExportOperations.TransformShape(circle, .5, default);
        await Assert.That(placed).IsEqualTo(new PlanarPathShapeRecord.Circle(new(double.MaxValue * .5, 0), .5));
        var tiny = new PlanarPathShapeRecord.Circle(default, double.Epsilon);
        await Assert.That(() => PlanarExportOperations.TransformShape(tiny, .5, default)).Throws<PlanarPathExportException>();
    }

    /// <summary>Preserves independently finite stored degree endpoints of circular arcs.</summary>
    [Test]
    [Arguments(350d, 10d)]
    [Arguments(45d, 45d)]
    [Arguments(double.MaxValue, -double.MaxValue)]
    public async Task Should_keep_the_arc_degree_fields_during_placement(double start, double end)
    {
        var arc = new PlanarPathShapeRecord.Arc(new(3, -1), 2, start, end);
        var expected = new PlanarPathShapeRecord.Arc(new(10, -1), 6, start, end);

        await Assert.That(PlanarExportOperations.TransformShape(arc, 3, new(1, 2))).IsEqualTo(expected);
    }

    /// <summary>Scales an authored ellipse axis as a vector while preserving its ratio and radian parameters.</summary>
    [Test]
    public async Task Should_place_an_ellipse_without_translating_its_major_axis()
    {
        var ellipse = new PlanarPathShapeRecord.Ellipse(new(10, -2), new(3, 4), .5, 5, 1);
        var expected = new PlanarPathShapeRecord.Ellipse(new(21, -3), new(6, 8), .5, 5, 1);

        await Assert.That(PlanarExportOperations.TransformShape(ellipse, 2, new(1, 1))).IsEqualTo(expected);
    }

    /// <summary>Validates both the original ellipse support and the final scaled axis.</summary>
    [Test]
    public async Task Should_refuse_an_ellipse_with_an_overflowing_source_or_a_collapsed_placed_axis()
    {
        var oversized = new PlanarPathShapeRecord.Ellipse(default, new(double.MaxValue, double.MaxValue), 1, 0, 1);
        var tiny = new PlanarPathShapeRecord.Ellipse(default, new(double.Epsilon, 0), .5, 0, 1);
        await Assert.That(PlanarExportOperations.TryGetEllipseBounds(tiny, out _)).IsTrue();

        await Assert.That(() => PlanarExportOperations.TransformShape(oversized, .125, default)).Throws<PlanarPathExportException>();
        await Assert.That(() => PlanarExportOperations.TransformShape(tiny, .5, default)).Throws<PlanarPathExportException>();
    }

    /// <summary>Maps only the controls of a rational spline or an unclamped polynomial spline.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_spline_degree_knots_and_weights(bool unclamped)
    {
        var spline = RationalSpline();
        if (unclamped)
            spline = spline with { Knots = [0, .25, .5, 1, 1, 1], Weights = [] };

        var placed = (PlanarPathShapeRecord.Spline)PlanarExportOperations.TransformShape(spline, 2, new(1, -2));

        Coordinate2[] expected = [new(1, -2), new(5, 6), new(9, -2)];
        await Assert.That(placed.Controls.SequenceEqual(expected)).IsTrue();
        await Assert.That(placed.Degree).IsEqualTo(spline.Degree);
        await Assert.That(placed.Knots.SequenceEqual(spline.Knots)).IsTrue();
        await Assert.That(placed.Weights.SequenceEqual(spline.Weights)).IsTrue();
    }

    /// <summary>Rejects discontinuous interior knots, excess endpoint knots, and invalid rational weights.</summary>
    [Test]
    public async Task Should_refuse_an_invalid_spline_before_placement()
    {
        var spline = RationalSpline();
        var disconnected = spline with
        {
            Knots = [0, 0, 0, .5, .5, .5, 1, 1, 1], Controls = [default, default, default, default, default, default], Weights = [],
        };
        var repeatedEnd = spline with { Knots = [0, 0, 0, 0, 1, 1, 1], Controls = [.. spline.Controls, default], Weights = [] };

        await Assert.That(() => PlanarExportOperations.TransformShape(disconnected, 2, default)).Throws<PlanarPathExportException>();
        await Assert.That(() => PlanarExportOperations.TransformShape(repeatedEnd, 2, default)).Throws<PlanarPathExportException>();
        await Assert.That(() => PlanarExportOperations.TransformShape(spline with { Weights = [1, 0, 1] }, 2, default))
            .Throws<PlanarPathExportException>();
    }

    /// <summary>Uses the existing raw bulged-polyline placement when dispatched through the shape API.</summary>
    [Test]
    public async Task Should_dispatch_a_bulged_polyline_to_its_existing_placement()
    {
        var polyline = new PlanarPathShapeRecord.Polyline([new(new(-1, 0), 1), new(new(1, 0), -1)], true);
        var expected = PlanarExportOperations.TransformBulgedPolyline(polyline, 2, new(3, 4));
        var placed = (PlanarPathShapeRecord.Polyline)PlanarExportOperations.TransformShape(polyline, 2, new(3, 4));

        await Assert.That(placed.Closed).IsTrue();
        await Assert.That(placed.Vertices.SequenceEqual(expected.Vertices)).IsTrue();
        await Assert.That(() => PlanarExportOperations.TransformShape(polyline, -1, default)).Throws<ArgumentOutOfRangeException>();
    }

    private static PlanarPathShapeRecord.Spline RationalSpline() =>
        new(2, [0, 0, 0, 1, 1, 1], [default, new(2, 4), new(4, 0)], [1, .5, 1]);
}
