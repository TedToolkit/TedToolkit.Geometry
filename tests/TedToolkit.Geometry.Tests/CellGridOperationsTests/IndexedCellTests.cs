using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.CellGridOperationsTests;

internal sealed class IndexedCellTests
{
    /// <summary>Compares signed lattice indices, full opening geometry, and stored area with native planned cells.</summary>
    [Test]
    [Arguments("hexagon", CellGridShapeRecord.Hexagon, CellCenterGridRecord.Hexagonal, 8)]
    [Arguments("square", CellGridShapeRecord.Square, CellCenterGridRecord.Hexagonal, 8)]
    [Arguments("triangle", CellGridShapeRecord.Triangle, CellCenterGridRecord.Hexagonal, 8)]
    [Arguments("hex-circles", CellGridShapeRecord.Circle, CellCenterGridRecord.Hexagonal, 8)]
    [Arguments("square-circles", CellGridShapeRecord.Circle, CellCenterGridRecord.Square, 8)]
    [Arguments("pentagons", CellGridShapeRecord.RegularPolygon, CellCenterGridRecord.Hexagonal, 5)]
    [Arguments("heptagons", CellGridShapeRecord.RegularPolygon, CellCenterGridRecord.Square, 7)]
    public async Task Should_match_center_area_and_complete_openings(string name, CellGridShapeRecord shape,
        CellCenterGridRecord grid, int sides)
    {
        var specification = new CellGridSpecificationRecord(shape, sides, grid, 4.2, .75, .23, new(1.25, -3.5), CellGridClippingRecord.Whole);
        var portable = JsonSerializer.Deserialize<CellGridSpecificationRecord>(JsonSerializer.Serialize(specification))!;
        var reference = (await CurvatureSampleReference.Read())[$"cell-lattice-{name}"];
        var offset = 0;
        foreach (var index in new[] { new CellGridIndex(-2, 1), new CellGridIndex(-2, 2) })
        {
            var cell = CellGridOperations.GetWholeCell(portable, index);
            var center = CellGridOperations.GetCenter(portable, index);
            await Assert.That(new CellGridIndex(cell.I, cell.J)).IsEqualTo(index);
            await Assert.That(center).IsEqualTo(cell.Center);
            await Near(center.X, reference[offset++]);
            await Near(center.Y, reference[offset++]);
            await Near(cell.Area, reference[offset++]);
            await Assert.That(cell.Outline.Segments.Length).IsEqualTo((int)reference[offset++]);
            foreach (var segment in cell.Outline.Segments)
            {
                double[] values = segment switch
                {
                    ProfileLineRecord line => [0, line.Start.X, line.Start.Y, line.End.X, line.End.Y, 0],
                    ProfileArcRecord arc => [1, arc.Center.X, arc.Center.Y, arc.Radius, arc.StartAngleRadians, arc.SweepRadians],
                    _ => throw new InvalidOperationException("Unexpected grid cell primitive."),
                };
                foreach (var value in values)
                    await Near(value, reference[offset++]);
            }
            var copied = JsonSerializer.Deserialize<WholeGridCellRecord>(JsonSerializer.Serialize(cell))!;
            var loop = PlanarProfileConverter.ToKernel(copied.Outline);
            await Assert.That(loop.IsClosed(1e-12)).IsTrue();
            await Assert.That(loop.Contains(new(center.X, center.Y)) == true).IsTrue();
            var measured = loop.GetSignedArea();
            await Assert.That(measured.Value > measured.ErrorBound).IsTrue();
            await Near(measured.Value, cell.Area);
        }
        await Assert.That(offset).IsEqualTo(reference.Length);
    }

    /// <summary>Checks the default specification, signed extreme indices, and native input range refusals.</summary>
    [Test]
    public async Task Should_keep_phase_and_validate_the_stored_settings()
    {
        var native = await CurvatureSampleReference.Read();
        var settings = new CellGridSpecificationRecord();
        var large = CellGridOperations.GetCenter(settings, new(long.MinValue, long.MaxValue));
        var reference = native["cell-lattice-defaults"];
        await Assert.That(settings.Size).IsEqualTo(reference[0]);
        await Assert.That(settings.Web).IsEqualTo(reference[1]);
        await Assert.That(settings.Sides).IsEqualTo((int)reference[2]);
        await Near(large.X, reference[3]);
        await Near(large.Y, reference[4]);
        var cases = new[]
        {
            settings with { Size = .0001 },
            settings with { AngleRadians = double.NaN },
            settings with { Shape = CellGridShapeRecord.RegularPolygon, Sides = 2 },
            settings with { Clipping = CellGridClippingRecord.Free, SnapInset = 1 },
            settings with { Margin = 1, Clipping = CellGridClippingRecord.Whole, KeepoutClipping = CellGridClippingRecord.Snap },
            settings with { Shape = CellGridShapeRecord.Circle, Sides = 0 },
        };
        for (var i = 0; i < cases.Length; i++)
        {
            var spec = cases[i];
            if (native["cell-lattice-refusals"][i] == 1)
                await Assert.That(() => CellGridOperations.GetCenter(spec, default)).Throws<ArgumentException>();
            else
                await Assert.That(CellGridOperations.GetCenter(spec, default)).IsEqualTo(spec.Anchor);
        }
        await Assert.That(() => CellGridOperations.GetWholeCell(settings, new(long.MinValue, long.MaxValue))).Throws<ArithmeticException>();
        await Assert.That(() => CellGridOperations.GetWholeCell(settings with { Shape = CellGridShapeRecord.Circle },
            new(long.MinValue, long.MaxValue))).Throws<ArithmeticException>();
    }

    /// <summary>Checks parity for adjacent triangles and the phase shift caused by moving the anchor.</summary>
    [Test]
    public async Task Should_alternate_triangle_orientation_and_shift_as_one_lattice()
    {
        var spec = new CellGridSpecification(CellGridShape.Triangle, Size: 4, Web: 1);
        var lattice = new CellGridLattice(spec);
        var up = lattice.GetWholeCell(new(0, 0));
        var down = lattice.GetWholeCell(new(1, 0));
        await Near(up.Outline.Segments[2].Start.Y - up.Center.Y, 4);
        await Near(down.Outline.Segments[2].Start.Y - down.Center.Y, -4);
        var shift = lattice.GetCenter(new(2, 0));
        var moved = new CellGridLattice(spec with { Anchor = shift });
        var index = new CellGridIndex(-3, 2);
        var a = moved.GetCenter(index);
        var b = lattice.GetCenter(new(index.I + 2, index.J));
        await Near(a.X, b.X);
        await Near(a.Y, b.Y);
    }

    private static async Task Near(double actual, double expected) =>
        await Assert.That(Math.Abs(actual - expected)).IsLessThan(3e-13 * (1 + Math.Abs(expected)));
}
