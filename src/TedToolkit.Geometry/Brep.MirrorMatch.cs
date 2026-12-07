namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Matches one boundary edge of a spline sheet to its reflection in a plane.</summary>
    /// <param name="edge">The edge of the sheet to match.</param>
    /// <param name="plane">The point and normal specifying the mirror plane.</param>
    /// <param name="order">The requested geometric continuity.</param>
    /// <param name="rows">The number of rows to move and how the motion spreads.</param>
    /// <param name="held">The tolerance floor for each protected measurement.</param>
    /// <returns>The rebuilt sheet and seam measurements.</returns>
    /// <exception cref="ArgumentException">The edge, mirror plane or match settings are invalid.</exception>
    /// <exception cref="NotSupportedException">The match makes a protected seam measurement worse.</exception>
    public (Brep Sheet, SurfaceSeamBounds Seam) MatchSplineSheetToMirrorPlane(BrepEdgeId edge, Plane3d plane,
        SurfaceSeamMatchOrder order, SurfaceSeamMatchRows rows, SurfaceSeamBounds held = default)
    {
        if (!held.IsValid)
            throw new ArgumentOutOfRangeException(nameof(held));
        var (surface, side) = ReadSplineMatchSide(edge);
        var result = surface.MatchBoundaryToMirrorPlane(side, plane, order, rows);
        CheckProtectedSeam(result, order, held);
        return (WithSplineSheetControlSurface(result.Surface), result.After);
    }

    /// <summary>Matches one edge of this polynomial spline sheet to an edge of another sheet.</summary>
    /// <param name="edge">The edge of this sheet to edit.</param>
    /// <param name="target">The sheet supplying the fixed target.</param>
    /// <param name="targetEdge">The target edge.</param>
    /// <param name="order">The required geometric continuity at the stations.</param>
    /// <param name="rows">The rows to move and how the motion spreads.</param>
    /// <param name="held">The tolerance floor for each protected measurement.</param>
    /// <returns>The rebuilt sheet and seam measurements.</returns>
    /// <exception cref="ArgumentNullException">The target is null.</exception>
    /// <exception cref="ArgumentException">An edge, spline form or match setting is incompatible.</exception>
    /// <exception cref="NotSupportedException">The match would make a protected seam measurement worse.</exception>
    public (Brep Sheet, SurfaceSeamBounds Seam) MatchSplineSheetEdge(BrepEdgeId edge, Brep target, BrepEdgeId targetEdge,
        SurfaceSeamMatchOrder order, SurfaceSeamMatchRows rows, SurfaceSeamBounds held = default)
    {
        ArgumentNullException.ThrowIfNull(target);
        if (!held.IsValid)
            throw new ArgumentOutOfRangeException(nameof(held));
        var (source, side) = ReadSplineMatchSide(edge);
        var (other, otherSide) = target.ReadSplineMatchSide(targetEdge);
        var result = source.MatchBoundaryTo(side, other, otherSide, order, rows);
        CheckProtectedSeam(result, order, held);
        return (WithSplineSheetControlSurface(result.Surface), result.After);
    }

    private (BSplineSurface Surface, SurfaceBoundarySides Side) ReadSplineMatchSide(BrepEdgeId edge)
    {
        var (surface, sides) = ReadSplineSheetSides();
        var side = Array.FindIndex(sides, side => side.Trim.Edge == edge);
        if (side < 0)
            throw new ArgumentOutOfRangeException(nameof(edge), "The edge must bound the spline sheet.");
        return (surface, sides[side].Side);
    }

    private static void CheckProtectedSeam(SurfaceSeamMatchResult result, SurfaceSeamMatchOrder order, SurfaceSeamBounds held)
    {
        var before = result.Before;
        var after = result.After;
        if (after.Gap > Math.Max(before.Gap, held.Gap) ||
            order >= SurfaceSeamMatchOrder.Tangent && after.NormalAngle > Math.Max(before.NormalAngle, held.NormalAngle) ||
            order >= SurfaceSeamMatchOrder.Curvature && after.CurvatureJump > Math.Max(before.CurvatureJump, held.CurvatureJump))
            throw new NotSupportedException("The match would make a protected seam measurement worse.");
    }
}
