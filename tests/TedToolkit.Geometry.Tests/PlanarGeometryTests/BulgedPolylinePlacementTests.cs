using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarGeometryTests;

internal sealed class BulgedPolylinePlacementTests
{
    /// <summary>Matches the native placed two-semicircle record while keeping its authored closed seam.</summary>
    [Test]
    public async Task Should_place_a_closed_bulged_polyline_without_refitting_it()
    {
        var source = new PlanarPathShapeRecord.Polyline([new(new(-1, 0), 1), new(new(1, 0), 1)], true);

        var placed = PlanarExportOperations.TransformBulgedPolyline(source, 2, new(3, 4));

        BulgedPathVertexRecord[] expected = [new(new(1, 4), 1), new(new(5, 4), 1)];
        await Assert.That(placed.Closed).IsTrue();
        await Assert.That(placed.Vertices.SequenceEqual(expected)).IsTrue();
    }

    /// <summary>Keeps zero-length authored straight edges and the outgoing bulges, including negative zero.</summary>
    [Test]
    public async Task Should_preserve_authored_repeated_vertices_and_raw_bulge_bits()
    {
        var negativeZero = BitConverter.Int64BitsToDouble(long.MinValue);
        var source = new PlanarPathShapeRecord.Polyline([new(default, negativeZero), new(default, -.5), new(new(2, 0), negativeZero)],
            false);

        var placed = PlanarExportOperations.TransformBulgedPolyline(source, 2, new(3, 4));

        await Assert.That(placed.Closed).IsFalse();
        await Assert.That(placed.Vertices[0].Point).IsEqualTo(new Coordinate2(3, 4));
        await Assert.That(placed.Vertices[1].Point).IsEqualTo(placed.Vertices[0].Point);
        await Assert.That(placed.Vertices[2].Point).IsEqualTo(new Coordinate2(7, 4));
        await Assert.That(placed.Vertices.Select(vertex => BitConverter.DoubleToInt64Bits(vertex.Bulge)).SequenceEqual(
            source.Vertices.Select(vertex => BitConverter.DoubleToInt64Bits(vertex.Bulge)))).IsTrue();
    }

    /// <summary>Copies the native little arc even when its supporting-circle interval enclosure cannot be formed.</summary>
    [Test]
    public async Task Should_place_an_admitted_arc_whose_interval_bounds_underflow()
    {
        var source = new PlanarPathShapeRecord.Polyline([new(default, 1e-200), new(new(1e-200, 0), 0)], false);

        var placed = PlanarExportOperations.TransformBulgedPolyline(source, 1, default);

        await Assert.That(PlanarExportOperations.TryGetBulgedBounds(source.Vertices.AsSpan(), source.Closed, out _)).IsFalse();
        await Assert.That(placed.Closed).IsFalse();
        await Assert.That(placed.Vertices.SequenceEqual(source.Vertices)).IsTrue();
    }

    /// <summary>Uses fused placement when a separate multiply would overflow before translation.</summary>
    [Test]
    public async Task Should_use_fused_multiply_add_for_each_polyline_coordinate()
    {
        var source = new PlanarPathShapeRecord.Polyline([new(new(1e308, 1), 0), new(new(1e308, 2), 0)], false);
        var observed = (await SolidCoreReference.ReadObservations("geometric_queries",
            "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))["path-export-transforms"];

        var placed = PlanarExportOperations.TransformBulgedPolyline(source, 2, new(-1e308, -6));

        await Assert.That(placed.Vertices[0].Point).IsEqualTo(new Coordinate2(observed[0], observed[1]));
        await Assert.That(placed.Vertices[1].Point).IsEqualTo(new Coordinate2(1e308, -2));
    }

    /// <summary>Refuses coalesced distinct endpoints on an ordinary edge or on the closing edge.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_placement_that_collapses_an_edge(bool closingEdge)
    {
        var source = closingEdge
            ? new PlanarPathShapeRecord.Polyline([new(default, 0), new(new(0, 1), 0), new(new(1, 0), 0)], true)
            : new PlanarPathShapeRecord.Polyline([new(default, 0), new(new(1, 0), 0)], false);

        await Assert.That(() => PlanarExportOperations.TransformBulgedPolyline(source, 1, new(1e300, 0)))
            .Throws<PlanarPathExportException>();
    }

    /// <summary>Checks the placed arc again when its distinct endpoints survive but its radius underflows.</summary>
    [Test]
    public async Task Should_refuse_an_unrepresentable_placed_arc_with_distinct_ends()
    {
        var source = new PlanarPathShapeRecord.Polyline([new(default, 1), new(new(1, 0), 0)], false);
        var endpoint = new Coordinate2(double.Epsilon, 0);
        await Assert.That(PlanarExportOperations.TryTransformPoint(source.Vertices[1].Point, double.Epsilon, default, out var point)).IsTrue();
        await Assert.That(point).IsEqualTo(endpoint);

        await Assert.That(() => PlanarExportOperations.TransformBulgedPolyline(source, double.Epsilon, default))
            .Throws<PlanarPathExportException>();
    }

    /// <summary>Rejects invalid placement settings and invalid source geometry.</summary>
    [Test]
    public async Task Should_refuse_invalid_placement_settings_and_source_geometry()
    {
        var source = new PlanarPathShapeRecord.Polyline([new(default, 0), new(new(1, 0), 0)], false);
        var invalid = source with { Vertices = source.Vertices.SetItem(1, new(new(1, 0), .5)) };

        await Assert.That(() => PlanarExportOperations.TransformBulgedPolyline(source, 0, default)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => PlanarExportOperations.TransformBulgedPolyline(source, 1, new(double.NaN, 0)))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => PlanarExportOperations.TransformBulgedPolyline(invalid, 1, default)).Throws<PlanarPathExportException>();
    }
}
