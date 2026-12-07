using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Cuts a portable tensor-product spline into a rectangular grid of faces.</summary>
    /// <param name="surface">The spline to split.</param>
    /// <param name="uCuts">Strictly increasing cuts inside the active U interval.</param>
    /// <param name="vCuts">Strictly increasing cuts inside the active V interval.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance.</param>
    /// <returns>A portable sheet in the source chart, ordered by U interval then V interval.</returns>
    public static BrepRecord CreateSplineSheetGrid(SplineSurfaceRecord surface, ReadOnlySpan<double> uCuts,
        ReadOnlySpan<double> vCuts, double tolerance = Brep.DefaultTolerance) =>
        BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSplineSheetGrid((BSplineSurface)SurfaceConverter.ToKernel(surface),
            uCuts, vCuts, tolerance));

    /// <summary>Reads the exact spline and face map from a portable tensor-product sheet grid.</summary>
    /// <param name="sheet">The sheet to inspect.</param>
    /// <param name="grid">The joined surface and cell map on success.</param>
    /// <returns>True when the whole spline faces have the shared basis and controls of one grid.</returns>
    public static bool TryReadSplineSheetGrid(BrepRecord sheet, [NotNullWhen(true)] out BrepSplineSheetGrid? grid) =>
        BrepConverter.ToKernel(sheet).TryReadSplineSheetGrid(out grid);
}
