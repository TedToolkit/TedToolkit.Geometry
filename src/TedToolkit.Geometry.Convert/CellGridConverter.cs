using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

/// <summary>Converts planar cell-grid settings and openings.</summary>
public static class CellGridConverter
{
    /// <summary>Copies portable settings to their kernel representation.</summary>
    /// <param name="specification">The stored grid settings.</param>
    /// <returns>The kernel settings, ready for lattice validation.</returns>
    public static CellGridSpecification ToKernel(CellGridSpecificationRecord specification)
    {
        ArgumentNullException.ThrowIfNull(specification);
        return new((CellGridShape)specification.Shape, specification.Sides, (CellCenterGrid)specification.CenterGrid,
            specification.Size, specification.Web, specification.AngleRadians, new(specification.Anchor.X, specification.Anchor.Y),
            (CellGridClipping)specification.Clipping, (CellGridClipping?)specification.KeepoutClipping,
            specification.SnapInset, specification.Margin)
        {
            Seed = specification.Seed,
            Irregularity = specification.Irregularity ?? CellGridSpecification.DefaultVoronoiIrregularity,
            CornerRadius = specification.CornerRadius,
        };
    }

    /// <summary>Copies a sketched cell and its layout to their kernel representation.</summary>
    /// <param name="cell">The stored profile and layout.</param>
    /// <returns>The kernel cell, ready for validation and placement.</returns>
    public static SketchCell ToKernel(SketchCellRecord cell)
    {
        ArgumentNullException.ThrowIfNull(cell);
        return ReadSketchCell(cell, PlanarProfileConverter.ToKernel(cell.Profile));
    }

    internal static SketchCell ToKernelSketchLayout(SketchCellRecord cell)
    {
        ArgumentNullException.ThrowIfNull(cell);
        return ReadSketchCell(cell, new([]));
    }

    private static SketchCell ReadSketchCell(SketchCellRecord cell, PlanarProfileLoop profile) =>
        new(profile, cell.PitchX, cell.PitchY, cell.Origin is { } origin ? new Point2d(origin.X, origin.Y) : null,
            cell.Stagger, cell.CellAngleRadians, cell.Flip);

    /// <summary>Copies a complete opening to a portable record.</summary>
    /// <param name="cell">The opening in sketch coordinates.</param>
    /// <returns>The portable index, center, analytic boundary and area.</returns>
    public static WholeGridCellRecord ToRecord(WholeGridCell cell)
    {
        ArgumentNullException.ThrowIfNull(cell);
        return new(cell.Index.I, cell.Index.J, new(cell.Center.X, cell.Center.Y),
            PlanarProfileConverter.ToRecord(cell.Outline), cell.Area);
    }

    /// <summary>Copies the openings and aggregate results of a planned field.</summary>
    /// <param name="plan">The computed cell grid plan.</param>
    /// <returns>The portable plan and oriented opening boundaries.</returns>
    public static CellGridPlanRecord ToRecord(CellGridPlan plan)
    {
        ArgumentNullException.ThrowIfNull(plan);
        return new([.. plan.Cells.Select(cell => new CellGridOpeningRecord(cell.Index.I, cell.Index.J,
            (CellOpeningKindRecord)cell.Kind, new(cell.Center.X, cell.Center.Y),
            [.. cell.Loops.Select(PlanarProfileConverter.ToRecord)], cell.Area))],
            plan.WholeCount, plan.PartialCount, plan.OpenArea, plan.Warnings) { FallbackCount = plan.FallbackCount };
    }
}
