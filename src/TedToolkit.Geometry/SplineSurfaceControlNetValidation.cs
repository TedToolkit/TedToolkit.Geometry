// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline-specific control-net tests in surface/surface/assert_valid.rs.

namespace TedToolkit.Geometry;

/// <summary>A patch boundary at an interior knot whose active controls coincide.</summary>
/// <param name="KnotAxis">The axis fixed at the interior knot.</param>
/// <param name="Knot">The fixed parameter.</param>
/// <param name="TransverseSpan">The span on the other axis over which the boundary collapses.</param>
/// <param name="Side">The contributing side of a full break, or null at a shared knot line.</param>
public readonly record struct SplineSurfaceControlPole(SurfaceParameterAxis KnotAxis, double Knot,
    ParameterInterval TransverseSpan, SplineKnotSide? Side);

/// <summary>The spline-specific control-net validity tests that failed.</summary>
[Flags]
public enum SplineSurfaceControlNetIssues
{
    /// <summary>The scan found no control-net issue.</summary>
    None = 0,
    /// <summary>The active controls of part of an interior knot line form a pole.</summary>
    InternalPole = 1,
    /// <summary>The supporting control lines of an interior iso line are individually point-sized.</summary>
    DegenerateControlLine = 2,
    /// <summary>A line of the control grid turns back by more than 170 degrees.</summary>
    ReversingGrid = 4,
}

public sealed partial class BSplineSurface
{
    /// <summary>Finds the first collapsed patch boundary on an interior knot line.</summary>
    /// <param name="distanceTolerance">A finite, positive model-space distance for control coincidence.</param>
    /// <param name="cancellationToken">Cancels the knot and control scans.</param>
    /// <returns>The pole span, scanning U knots before V knots, or null.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance is nonpositive or nonfinite.</exception>
    /// <exception cref="OperationCanceledException">The scan was canceled.</exception>
    public SplineSurfaceControlPole? FindInternalControlNetPole(double distanceTolerance = SplineSurfaceControlNetValidation.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        SplineSurfaceControlNetValidation.ValidateTolerance(distanceTolerance);
        return SplineSurfaceControlNetValidation.FindPole(ControlPoints, KnotsU, DegreeU, KnotsV, DegreeV,
            distanceTolerance, cancellationToken);
    }

    /// <summary>Checks the spline's natural control net for a collapsed knot span, degenerate line, or reversal.</summary>
    /// <param name="cancellationToken">Cancels the knot and control scans.</param>
    /// <returns>The first applicable spline-specific validity issue.</returns>
    /// <remarks>Applies the control-net tests in order on nondegenerate surfaces. The degenerate-line test
    /// measures the extent of each supporting control line at an interior knot. Its scan continues through
    /// collapsed constant-U lines and then constant-V lines, stopping at the first noncollapsed interior line.
    /// The reversal test skips steps within coordinate rounding and compares across the seams of closed lines.</remarks>
    /// <exception cref="ArithmeticException">A surface measurement exceeds the available precision.</exception>
    /// <exception cref="OperationCanceledException">The scan was canceled.</exception>
    public SplineSurfaceControlNetIssues CheckControlNet(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        const double tolerance = SplineSurfaceControlNetValidation.DefaultTolerance;
        var (point, curve) = CheckFaceSupportDegeneracy(ActiveSurfaceBounds, natural: true, tolerance, cancellationToken);
        if (point || curve)
            return SplineSurfaceControlNetIssues.None;
        if (FindInternalControlNetPole(tolerance, cancellationToken).HasValue)
            return SplineSurfaceControlNetIssues.InternalPole;
        if (SplineSurfaceControlNetValidation.HasDegenerateControlLine(this, tolerance, cancellationToken))
            return SplineSurfaceControlNetIssues.DegenerateControlLine;
        var closedU = IsClosed(SurfaceParameterAxis.U, distanceTolerance: tolerance);
        var closedV = IsClosed(SurfaceParameterAxis.V, distanceTolerance: tolerance);
        return SplineSurfaceControlNetValidation.GridReverses(ControlPoints, ControlPointCountV, closedU, closedV,
            cancellationToken) ? SplineSurfaceControlNetIssues.ReversingGrid : SplineSurfaceControlNetIssues.None;
    }
}

public sealed partial class HomogeneousBSplineSurface
{
    /// <summary>Finds the first collapsed patch boundary on an interior knot line.</summary>
    /// <param name="distanceTolerance">A finite, positive model-space distance for control coincidence.</param>
    /// <param name="cancellationToken">Cancels the knot and control scans.</param>
    /// <returns>The pole span, scanning U knots before V knots and the left side before the right at a full break, or null.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The distance is nonpositive or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A control has no finite Cartesian projection.</exception>
    /// <exception cref="OperationCanceledException">The scan was canceled.</exception>
    public SplineSurfaceControlPole? FindInternalControlNetPole(double distanceTolerance = SplineSurfaceControlNetValidation.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        SplineSurfaceControlNetValidation.ValidateTolerance(distanceTolerance);
        cancellationToken.ThrowIfCancellationRequested();
        var cartesian = new Point3d[_controls.Length];
        for (var i = 0; i < cartesian.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!_controls[i].TryGetCartesianPoint(out cartesian[i]))
                throw new ArithmeticException("A control point has no finite Cartesian projection.");
        }
        return SplineSurfaceControlNetValidation.FindPole(cartesian, KnotsU, DegreeU, KnotsV, DegreeV,
            distanceTolerance, cancellationToken);
    }
}

internal static class SplineSurfaceControlNetValidation
{
    internal const double DefaultTolerance = 1e-6;

    internal static void ValidateTolerance(double distanceTolerance)
    {
        if (!(distanceTolerance > 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
    }

    internal static SplineSurfaceControlPole? FindPole(ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> knotsU, int degreeU, ReadOnlySpan<double> knotsV, int degreeV, double distanceTolerance,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var countV = knotsV.Length - degreeV - 1;
        return FindPoleOnAxis(points, knotsU, degreeU, knotsV, degreeV, countV, 1,
                   SurfaceParameterAxis.U, distanceTolerance, cancellationToken) ??
               FindPoleOnAxis(points, knotsV, degreeV, knotsU, degreeU, 1, countV,
                   SurfaceParameterAxis.V, distanceTolerance, cancellationToken);
    }

    private static SplineSurfaceControlPole? FindPoleOnAxis(ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> knots, int degree, ReadOnlySpan<double> transverseKnots, int transverseDegree,
        int stride, int transverseStride, SurfaceParameterAxis axis, double distanceTolerance, CancellationToken cancellationToken)
    {
        var end = knots[knots.Length - degree - 1];
        for (var first = degree + 1; knots[first] < end;)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var knot = knots[first];
            var after = first + 1;
            while (knots[after] == knot)
                after++;
            if (knot > knots[degree])
            {
                var rows = degree - (after - first) + 1;
                var start = after - 1 - degree;
                if (rows == 0)
                {
                    var left = FindCollapsedSpan(points, transverseKnots, transverseDegree, (start - 1) * stride,
                        1, stride, transverseStride, distanceTolerance, cancellationToken);
                    if (left.HasValue)
                        return new(axis, knot, left.Value, SplineKnotSide.Left);
                    var right = FindCollapsedSpan(points, transverseKnots, transverseDegree, start * stride,
                        1, stride, transverseStride, distanceTolerance, cancellationToken);
                    if (right.HasValue)
                        return new(axis, knot, right.Value, SplineKnotSide.Right);
                }
                else
                {
                    var span = FindCollapsedSpan(points, transverseKnots, transverseDegree, start * stride,
                        rows, stride, transverseStride, distanceTolerance, cancellationToken);
                    if (span.HasValue)
                        return new(axis, knot, span.Value, null);
                }
            }
            first = after;
        }
        return null;
    }

    private static ParameterInterval? FindCollapsedSpan(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> knots, int degree,
        int offset, int rowCount, int stride, int transverseStride, double distanceTolerance, CancellationToken cancellationToken)
    {
        var end = knots.Length - degree - 1;
        for (var span = degree; span < end; span++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (knots[span] == knots[span + 1])
                continue;
            var first = offset + (span - degree) * transverseStride;
            var reference = points[first];
            var collapsed = true;
            for (var r = 0; r < rowCount && collapsed; r++)
                for (var c = r == 0 ? 1 : 0; c <= degree && collapsed; c++)
                    collapsed = points[first + r * stride + c * transverseStride].OffsetFrom(reference).Length < distanceTolerance;
            if (collapsed)
                return new(knots[span], knots[span + 1]);
        }
        return null;
    }

    // SolidCore surface/surface/assert_valid.rs::has_degenerate_control_point_row (test 3).
    internal static bool HasDegenerateControlLine(BSplineSurface surface, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(tolerance > 0))
            tolerance = 1e-5;

        var points = surface.ControlPoints;
        var countV = surface.ControlPointCountV;
        var (found, allCollapsed) = ScanDegenerateLines(points, surface.KnotsU, surface.DegreeU,
            countV, countV, 1, tolerance, cancellationToken);
        // The native scan carries its first noncollapsed-line decision into the V scan.
        return found || allCollapsed && ScanDegenerateLines(points, surface.KnotsV, surface.DegreeV,
            surface.ControlPointCountU, 1, countV, tolerance, cancellationToken).Found;
    }

    private static (bool Found, bool AllCollapsed) ScanDegenerateLines(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> knots,
        int degree, int lineLength, int lineStride, int pointStride, double tolerance, CancellationToken cancellationToken)
    {
        var lineCount = knots.Length - degree - 1;
        for (var line = 1; line < lineCount - 1; line++)
        {
            if (!IsCollapsedLine(points, line * lineStride, lineLength, pointStride, tolerance, cancellationToken))
                return (false, false);
            if (IsoLineCollapses(points, knots, degree, line, lineLength, lineStride, pointStride, tolerance, cancellationToken))
                return (true, false);
        }
        return (false, true);
    }

    private static bool IsoLineCollapses(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> knots, int degree,
        int line, int lineLength, int lineStride, int pointStride, double tolerance, CancellationToken cancellationToken)
    {
        var lineCount = knots.Length - degree - 1;
        for (var first = 0; first < knots.Length;)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var after = first + 1;
            // SolidCore's get_knots groups against the first distinct knot within effective zero.
            while (after < knots.Length && knots[after] - knots[first] <= 1e-12)
                after++;

            if (first > 0 && after < knots.Length)
            {
                // The basis functions that can be nonzero at this knot span the control lines
                // k + m - 1 - degree through k - 1, for multiplicity m and first knot index k.
                var low = after - 1 - degree;
                var high = first - 1;
                if (low > high)
                {
                    // At a full break the left and right limits each have a single supporting line.
                    if (line == high || line == low)
                        return true;
                }
                else if (low >= 0 && high < lineCount && low <= line && line <= high)
                {
                    var allCollapsed = true;
                    for (var support = low; support <= high && allCollapsed; support++)
                        allCollapsed = support == line || IsCollapsedLine(points, support * lineStride, lineLength,
                            pointStride, tolerance, cancellationToken);
                    if (allCollapsed)
                        return true;
                }
            }
            first = after;
        }
        return false;
    }

    private static bool IsCollapsedLine(ReadOnlySpan<Point3d> points, int offset, int count, int stride,
        double tolerance, CancellationToken cancellationToken)
    {
        var bounds = Bounds3d.Empty;
        for (var i = 0; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bounds = bounds.Include(points[offset + i * stride]);
            if (bounds.MaximumLength > tolerance)
                return false;
        }
        return true;
    }

    internal static bool GridReverses(ReadOnlySpan<Point3d> points, int countV, bool closedU, bool closedV,
        CancellationToken cancellationToken)
    {
        var countU = points.Length / countV;
        for (var u = 0; u < countU; u++)
            if (LineReverses(points, u * countV, countV, 1, closedV, cancellationToken))
                return true;
        for (var v = 0; v < countV; v++)
            if (LineReverses(points, v, countU, countV, closedU, cancellationToken))
                return true;
        return false;
    }

    private static bool LineReverses(ReadOnlySpan<Point3d> points, int offset, int count, int stride, bool closed,
        CancellationToken cancellationToken)
    {
        const double roundoff = 1.1102230246251565e-16;
        var factor = 2 * roundoff + CertifiedGeometry.Gamma(3);
        var reversal = Math.Cos(170 * Math.PI / 180);
        var first = default(Vector3d);
        var previous = default(Vector3d);
        var point = points[offset + (closed ? count - 1 : 0) * stride];
        for (var i = closed ? 0 : 1; i < count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = points[offset + i * stride];
            var step = next.OffsetFrom(point);
            var rounding = point.OffsetFrom(default).Scale(factor).Length + next.OffsetFrom(default).Scale(factor).Length;
            if (!step.IsFinite)
                step = next.OffsetFrom(default).Scale(.5).Subtract(point.OffsetFrom(default).Scale(.5));
            point = next;
            if (!step.TryGetLengthAndDirection(out var length, out var direction) || length <= rounding)
                continue;
            if (previous.Dot(direction) < reversal)
                return true;
            if (first == default)
                first = direction;
            previous = direction;
        }
        return closed && previous.Dot(first) < reversal;
    }
}
