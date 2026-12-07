using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Develops sheet geometry described by portable charts and boundaries.</summary>
public static partial class SheetDevelopmentOperations
{
    /// <summary>Gets the geometric cutback on each side of a shared edge for a portable lap rule.</summary>
    /// <param name="lap">The mitered or fixed cutback rule.</param>
    /// <param name="turnRadians">The signed turn from the first panel to the second, positive toward the material.</param>
    /// <param name="thickness">The sheet material thickness.</param>
    /// <returns>The first and second panel cutbacks, measured square to the edge on each surface.</returns>
    public static (double First, double Second) GetRipCutbacks(SheetRipLapRecord lap, double turnRadians, double thickness) =>
        SheetLayoutConverter.ToKernel(lap).GetCutbacks(turnRadians, thickness);

    /// <summary>Folds portable sheet and layout records into spatial panel and bend evaluators.</summary>
    /// <param name="sheet">The original authored sheet.</param>
    /// <param name="development">The flat pattern produced from that sheet.</param>
    /// <param name="roots">One spatial root frame per component of the layout.</param>
    /// <param name="cancellationToken">Cancels preparation and fold placement.</param>
    /// <returns>The folded sheet's spatial geometry queries and closure residuals.</returns>
    /// <inheritdoc cref="SheetLayout.Fold" path="/exception"/>
    public static SheetFold Fold(SheetDefinitionRecord sheet, SheetDevelopmentRecord development, ReadOnlySpan<FrameRecord> roots,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var frames = new Frame3d[roots.Length];
        for (var i = 0; i < roots.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            frames[i] = FrameConverter.ToKernel(roots[i]);
        }
        return SheetLayout.Fold(SheetLayoutConverter.ToKernel(sheet), SheetLayoutConverter.ToKernel(development), frames, cancellationToken);
    }

    /// <summary>Lays out seams and bends from a portable sheet definition.</summary>
    /// <param name="sheet">The authored panel, joint and cut data.</param>
    /// <param name="anchors">Prescribed positions of neutral panel charts.</param>
    /// <param name="cancellationToken">Cancels input conversion and layout.</param>
    /// <returns>The portable flat sheet and its panel, bend and cut relationships.</returns>
    /// <inheritdoc cref="SheetLayout.Develop" path="/remarks|/exception"/>
    public static SheetDevelopmentRecord Develop(SheetDefinitionRecord sheet, ReadOnlySpan<SheetPanelPlacementRecord> anchors = default,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var placements = new SheetPanelPlacement[anchors.Length];
        for (var i = 0; i < anchors.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            placements[i] = SheetLayoutConverter.ToKernel(anchors[i]);
        }
        var development = SheetLayout.Develop(SheetLayoutConverter.ToKernel(sheet), placements, cancellationToken);
        return SheetLayoutConverter.ToRecord(development);
    }

    /// <summary>Lays out one panel in the coordinates of its flat neutral chart.</summary>
    /// <param name="surface">The authored panel chart.</param>
    /// <param name="thickness">The positive, finite material thickness.</param>
    /// <param name="region">The boundary and holes in the authored chart.</param>
    /// <param name="cancellationToken">Cancels conversion or development.</param>
    /// <returns>The flat geometry and the source segment index of each output segment.</returns>
    /// <inheritdoc cref="SheetPanelChart.Develop" path="/exception"/>
    public static DevelopedSheetPanelRecord DevelopPanel(SheetPanelSurfaceRecord surface, double thickness,
        PlanarProfileRegionRecord region, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var chart = new SheetPanelChart(SheetPanelConverter.ToKernel(surface), thickness);
        return SheetPanelConverter.ToRecord(chart.Develop(PlanarProfileConverter.ToKernel(region), cancellationToken));
    }
}
