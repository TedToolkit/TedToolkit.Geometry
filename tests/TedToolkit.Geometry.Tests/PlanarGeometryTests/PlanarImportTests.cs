using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.PlanarGeometryTests;

internal sealed class PlanarImportTests
{
    [Test]
    public async Task Should_scale_both_coordinates_in_chord_units_like_solidcore()
    {
        (Point2d Point, double Leading, double Trailing)[] cases =
        [
            (new(.875, .15625), .25, 1.5),
            (new(.25, 0), .25, 1.5),
            (new(1.5, 0), .25, 1.5),
            (new(.5, -.125), 0, 1),
            (default, 0, 0),
            (default, 1, 0),
            (default, -double.MaxValue, double.MaxValue),
            (new(0, double.MaxValue), 0, .5),
            (new(double.NaN, 0), 0, 1),
        ];
        var native = (await Native())["chords"].Chunk(3).ToArray();
        await Assert.That(native.Length).IsEqualTo(cases.Length);
        for (var i = 0; i < cases.Length; i++)
        {
            var (point, leading, trailing) = cases[i];
            var row = native[i];
            var valid = PlanarGeometry.TryGetChordCoordinates(point, leading, trailing, out var actual);
            await Assert.That(valid).IsEqualTo(row[0] == 1);
            await Assert.That(actual).IsEqualTo(new Point2d(row[1], row[2]));
            var recordValid = PlanarImportOperations.TryGetChordCoordinates(new(point.X, point.Y), leading, trailing, out var portable);
            await Assert.That(recordValid).IsEqualTo(valid);
            await Assert.That(portable).IsEqualTo(new Coordinate2(actual.X, actual.Y));
        }
    }

    [Test]
    public async Task Should_distinguish_a_collapsed_minor_axis_from_invalid_source_data_like_solidcore()
    {
        (Point2d Center, Vector2d Major, double Ratio)[] cases =
        [
            (new(2, 1), new(3, 4), .5),
            (default, new(3e200, 4e200), .75),
            (default, default, .5),
            (new(double.PositiveInfinity, 1), new(3, 4), .5),
            (default, new(3, 4), 1.5),
            (default, new(double.Epsilon, 0), .25),
            (default, new(double.Epsilon, 0), 1),
        ];
        var native = (await Native())["ellipse"];
        await Assert.That(native.Length).IsEqualTo(cases.Length);
        for (var i = 0; i < cases.Length; i++)
        {
            var (center, major, ratio) = cases[i];
            var actual = PlanarGeometry.ClassifyEllipseSupport(center, major, ratio);
            await Assert.That(actual).IsEqualTo((EllipseSupportStatus)native[i]);
            await Assert.That(PlanarImportOperations.ClassifyEllipseSupport(new(center.X, center.Y), new(major.X, major.Y), ratio))
                .IsEqualTo(actual);
        }
    }

    [Test]
    public async Task Should_preserve_rounding_and_report_unit_conversion_collapse_like_solidcore()
    {
        var native = await Native();
        var scaling = native["scaling"];
        var actual = PlanarGeometry.ScaleCoordinates(new(2.5, -.125), 25.4);
        await Assert.That(actual).IsEqualTo(new Point2d(scaling[0], scaling[1]));
        await Assert.That(actual.X).IsEqualTo(scaling[2]);
        await Assert.That(PlanarImportOperations.ScaleCoordinates(new(2.5, -.125), 25.4))
            .IsEqualTo(new Coordinate2(actual.X, actual.Y));
        var tiny = new Point2d(double.Epsilon, -double.Epsilon);
        var underflow = PlanarGeometry.ScaleCoordinates(tiny, .25);
        await Assert.That(PlanarGeometry.HasCollapsedCoordinate(tiny, underflow)).IsEqualTo(scaling[3] == 1);
        await Assert.That(PlanarImportOperations.HasCollapsedCoordinate(new(tiny.X, tiny.Y), new(underflow.X, underflow.Y))).IsTrue();
        await Assert.That(PlanarGeometry.HasCollapsedCoordinate(default, default)).IsFalse();
        await Assert.That(BitConverter.DoubleToInt64Bits(underflow.Y) < 0).IsEqualTo(scaling[4] == 1);
        await Assert.That(double.IsInfinity(PlanarGeometry.ScaleCoordinates(new(double.MaxValue, 0), 2).X))
            .IsEqualTo(scaling[5] == 1);
        var anchor = native["anchor"];
        var point = PlanarGeometry.TransformSourceAnchor(new(1.0000000000000002, 1e16), 1.0000000000000002, new(-1.0000000000000004, -1e16));
        await Assert.That(point).IsEqualTo(new Point2d(anchor[0], anchor[1]));
        var portable = PlanarImportOperations.TransformSourceAnchor(new(1.0000000000000002, 1e16), 1.0000000000000002,
            new(-1.0000000000000004, -1e16));
        await Assert.That(portable).IsEqualTo(new Coordinate2(point.X, point.Y));
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("planar_import", "TEDTOOLKIT_PLANAR_IMPORT_REFERENCE");
}
