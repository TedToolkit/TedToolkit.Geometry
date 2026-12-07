// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts match_plane and its boundary row refinement in SolidCore's nurbs/srf_match.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The geometric continuity required at a matched surface boundary.</summary>
public enum SurfaceSeamMatchOrder
{
    /// <summary>Position continuity (G0).</summary>
    Position,
    /// <summary>Position and tangent-plane continuity (G1).</summary>
    Tangent,
    /// <summary>Position, tangent-plane and normal-curvature continuity (G2).</summary>
    Curvature,
}

/// <summary>Controls how far a match spreads from the boundary.</summary>
/// <param name="Count">The number of affected rows, from one to three.</param>
/// <param name="Blend">The fraction of the preceding row's displacement passed to each extra row, from zero to one.</param>
public readonly record struct SurfaceSeamMatchRows(int Count, double Blend = 0);

/// <summary>The maximum station measurements along a matched seam.</summary>
/// <param name="Gap">The positional gap in model units.</param>
/// <param name="NormalAngle">The angle between the unoriented normals in radians.</param>
/// <param name="CurvatureJump">The absolute jump in normal curvature across the seam.</param>
public readonly record struct SurfaceSeamBounds(double Gap, double NormalAngle, double CurvatureJump)
{
    internal bool IsValid => double.IsFinite(Gap) && Gap >= 0 &&
        double.IsFinite(NormalAngle) && NormalAngle >= 0 &&
        double.IsFinite(CurvatureJump) && CurvatureJump >= 0;
}

/// <summary>The surface and the change caused by a boundary match.</summary>
/// <param name="Surface">The refined surface with a matched boundary.</param>
/// <param name="Before">The seam measurements on the refined original surface.</param>
/// <param name="After">The seam measurements after matching.</param>
/// <param name="RowDisplacements">The maximum displacement of each of the first three rows from the boundary.</param>
public sealed record SurfaceSeamMatchResult(BSplineSurface Surface, SurfaceSeamBounds Before, SurfaceSeamBounds After,
    ImmutableArray<double> RowDisplacements);

public sealed partial class BSplineSurface
{
    private const double SeamMatchZero = 1e-12;
    private const int MaxMatchHalvings = 8;

    /// <summary>Matches a spline boundary to its own reflection in a plane.</summary>
    /// <param name="side">The side of the active parameter rectangle.</param>
    /// <param name="plane">The point and nonzero normal specifying the mirror plane.</param>
    /// <param name="order">The requested geometric continuity.</param>
    /// <param name="rows">The rows to move. Tangent and curvature continuity require at least two rows.</param>
    /// <returns>The edited spline, station measurements, and displacement of the first three rows.</returns>
    /// <remarks>The spline must be clamped and polynomial. The first row projects onto the plane.
    /// For tangent and curvature matching the second row leaves the plane perpendicularly.
    /// Measurements are taken at the boundary's Greville parameters. For a mirror seam the positional
    /// measurement is the distance from the boundary to the mirror plane.</remarks>
    /// <exception cref="ArgumentException">The inputs or spline form are invalid, or the seam cannot leave the plane to one side.</exception>
    /// <exception cref="ArithmeticException">The refinement or seam measurements cannot be represented.</exception>
    public SurfaceSeamMatchResult MatchBoundaryToMirrorPlane(SurfaceBoundarySides side, Plane3d plane,
        SurfaceSeamMatchOrder order, SurfaceSeamMatchRows rows)
    {
        var fixedRows = order == SurfaceSeamMatchOrder.Position ? 1 : 2;
        ValidateMatchSettings(order, rows, fixedRows);
        if (!plane.Origin.IsFinite || !plane.Normal.TryNormalizeDirection(out var normal))
            throw new ArgumentException("A finite mirror plane with a nonzero normal is required.", nameof(plane));
        RequireMatchableSpline();

        var turned = TurnMatchBoundary(side);
        var surface = turned.RefineMatchWidth(fixedRows, rows.Count);
        var before = surface.MeasureMirrorSeam(plane.Origin, normal);
        var source = surface.ControlPoints;
        var width = surface.ControlPointCountV;
        var controls = source.ToArray();
        for (var j = 0; j < width; j++)
            controls[j] = source[j].Along(normal, -normal.Dot(source[j].OffsetFrom(plane.Origin)));

        if (fixedRows == 2)
        {
            var offsets = new double[width];
            var reach = 0d;
            for (var j = 0; j < width; j++)
            {
                var offset = source[width + j].OffsetFrom(source[j]);
                reach = Math.Max(reach, offset.Length);
                offsets[j] = normal.Dot(offset);
            }
            var threshold = SeamMatchZero * (1 + reach);
            if (!(offsets.All(offset => offset > threshold) || offsets.All(offset => offset < -threshold)))
                throw new ArgumentException("The boundary must leave the mirror plane to one side.", nameof(plane));
            for (var j = 0; j < width; j++)
                controls[width + j] = controls[j].Along(normal, offsets[j]);
        }
        SpreadMatchRows(source, controls, width, fixedRows, rows);
        var matched = new BSplineSurface(surface.DegreeU, surface.DegreeV, controls, surface.KnotsU, surface.KnotsV);
        var after = matched.MeasureMirrorSeam(plane.Origin, normal);
        return new(matched.RestoreMatchBoundary(side), before, after, ReadMatchDisplacements(source, controls, width, rows.Count));
    }

    private static ImmutableArray<double> ReadMatchDisplacements(ReadOnlySpan<Point3d> source, ReadOnlySpan<Point3d> controls,
        int width, int rows)
    {
        var displacement = new double[3];
        for (var i = 0; i < rows; i++)
            for (var j = 0; j < width; j++)
            {
                var item = i * width + j;
                displacement[i] = Math.Max(displacement[i], controls[item].OffsetFrom(source[item]).Length);
            }
        return [.. displacement];
    }

    private static void SpreadMatchRows(ReadOnlySpan<Point3d> source, Span<Point3d> controls, int width, int from, SurfaceSeamMatchRows rows)
    {
        for (var i = from; i < rows.Count; i++)
            for (var j = 0; j < width; j++)
            {
                var item = i * width + j;
                controls[item] = source[item].Along(controls[item - width].OffsetFrom(source[item - width]), rows.Blend);
            }
    }

    private static void ValidateMatchSettings(SurfaceSeamMatchOrder order, SurfaceSeamMatchRows rows, int fixedRows)
    {
        if (order is < SurfaceSeamMatchOrder.Position or > SurfaceSeamMatchOrder.Curvature)
            throw new ArgumentOutOfRangeException(nameof(order));
        if (rows.Count < fixedRows || rows.Count > 3 || !(rows.Blend >= 0 && rows.Blend <= 1))
            throw new ArgumentOutOfRangeException(nameof(rows));
    }

    private void RequireMatchableSpline()
    {
        if (!Weights.IsEmpty || !IsClamped(KnotsU, DegreeU, ControlPointCountU) || !IsClamped(KnotsV, DegreeV, ControlPointCountV))
            throw new ArgumentException("A clamped polynomial spline is required.");
    }

    private BSplineSurface TurnMatchBoundary(SurfaceBoundarySides side) => side switch
    {
        SurfaceBoundarySides.MinimumU => this,
        SurfaceBoundarySides.MaximumU => ReverseU(),
        SurfaceBoundarySides.MinimumV => SwapUV(),
        SurfaceBoundarySides.MaximumV => SwapUV().ReverseU(),
        _ => throw new ArgumentOutOfRangeException(nameof(side), "Select one boundary side."),
    };

    private BSplineSurface RestoreMatchBoundary(SurfaceBoundarySides side) =>
        side == SurfaceBoundarySides.MaximumV ? ReverseU().SwapUV() : TurnMatchBoundary(side);

    private BSplineSurface RefineMatchWidth(int degree, int rows)
    {
        var surface = DegreeU < degree ? ElevateDegreeU(degree) : this;
        for (var i = 0; i < MaxMatchHalvings && surface.ControlPointCountU <= rows + 1; i++)
        {
            var knots = surface.KnotsU;
            var start = knots[surface.DegreeU];
            var end = knots[surface.DegreeU + 1];
            var middle = double.Lerp(start, end, .5);
            if (!(start < middle && middle < end))
                break;
            surface = surface.InsertKnotsU([middle]);
        }
        return surface.ControlPointCountU >= rows + 2 ? surface :
            throw new ArithmeticException("The boundary cannot be refined to leave two unaffected rows.");
    }

    private SurfaceSeamBounds MeasureMirrorSeam(Point3d origin, Vector3d mirror)
    {
        var gap = 0d;
        var angle = 0d;
        var curvature = 0d;
        for (var j = 0; j < ControlPointCountV; j++)
        {
            var jet = ReadMatchJet(DomainU.Start, GetMatchStation(j));
            var normal = jet.GetUnitNormal();
            var reflected = Reflect(normal);
            if (reflected.Dot(normal) < 0)
                reflected = reflected.Scale(-1);
            gap = Math.Max(gap, Math.Abs(mirror.Dot(jet.Point.OffsetFrom(origin))));
            angle = Math.Max(angle, Math.Atan2(normal.Cross(reflected).Length, normal.Dot(reflected)));
            var length = jet.U.Length;
            if (length > Math.Sqrt(SeamMatchZero))
            {
                var jump = jet.UU.Dot(normal) - Reflect(jet.UU).Dot(reflected);
                curvature = Math.Max(curvature, Math.Abs(jump / length / length));
            }
        }
        var measurements = new SurfaceSeamBounds(gap, angle, curvature);
        return measurements.IsValid ? measurements : throw new ArithmeticException("The seam measurements exceed the finite range.");

        Vector3d Reflect(Vector3d direction) => direction.Subtract(mirror.Scale(2 * mirror.Dot(direction)));
    }
}
