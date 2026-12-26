using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Builds an editable T-spline from an odd-degree tensor support, preserving its active chart.</summary>
    public static TSplineSurfaceRecord CreateTSpline(SplineSurfaceRecord source)
    {
        ArgumentNullException.ThrowIfNull(source);
        var spline = (BSplineSurface)SurfaceConverter.ToKernel(source);
        return (TSplineSurfaceRecord)SurfaceConverter.ToRecord(TSplineSurface3d.FromTensor(spline));
    }

    /// <summary>Locally splits the cells containing the parameter points from left to right in input order.</summary>
    public static TSplineSurfaceRecord SplitTSplineCells(TSplineSurfaceRecord cage, ReadOnlySpan<Point2d> picks) =>
        (TSplineSurfaceRecord)SurfaceConverter.ToRecord(ReadCage(cage).SplitCells(picks));

    /// <summary>Combines picked rectangles and preserves the controls on their outlines.</summary>
    public static TSplineSurfaceRecord MergeTSplineCells(TSplineSurfaceRecord cage, ReadOnlySpan<Point2d> picks) =>
        (TSplineSurfaceRecord)SurfaceConverter.ToRecord(ReadCage(cage).MergeCells(picks));

    /// <summary>Applies visible control displacements, including the effect on the hidden frame at an edge.</summary>
    public static TSplineSurfaceRecord MoveTSplineControls(TSplineSurfaceRecord cage, ReadOnlySpan<TSplineControlShift> moves) =>
        (TSplineSurfaceRecord)SurfaceConverter.ToRecord(ReadCage(cage).MoveControlPoints(moves));

    /// <summary>Refines the current cage into one exact tensor support without changing its parameterization.</summary>
    /// <exception cref="NotSupportedException">The grid cannot be completed within the refinement limits.</exception>
    public static SplineSurfaceRecord ToSplineSurface(TSplineSurfaceRecord cage) =>
        (SplineSurfaceRecord)SurfaceConverter.ToRecord(ReadCage(cage).AsOneTensor().ToTensor());

    private static TSplineSurface3d ReadCage(TSplineSurfaceRecord cage) => (TSplineSurface3d)SurfaceConverter.ToKernel(cage);
}
