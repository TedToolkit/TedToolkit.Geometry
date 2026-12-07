// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's curve/step_edge.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The parameters of a STEP edge in the order of its authored vertices.</summary>
/// <param name="Start">The parameter at the authored start vertex.</param>
/// <param name="End">The parameter at the authored end vertex.</param>
/// <param name="HasSenseMismatch">Whether the vertex order and same-sense flag disagree on an open support.</param>
/// <param name="StartGap">The distance from the authored start vertex to the evaluated curve point.</param>
/// <param name="EndGap">The distance from the authored end vertex to the evaluated curve point.</param>
public readonly record struct StepEdgeParameters(double Start, double End, bool HasSenseMismatch, double StartGap, double EndGap)
{
    /// <summary>Gets the two bounds in increasing parameter order.</summary>
    public ParameterInterval Interval => new(Start, End);

    /// <summary>Gets whether the authored edge runs in decreasing parameter order.</summary>
    public bool IsReversed => Start > End;

    /// <summary>Recovers the interval on the original curve for an edge between two distinct vertex entities.</summary>
    /// <param name="curve">The STEP edge support, with a full conic for a circle or ellipse.</param>
    /// <param name="start">The finite position of the authored start vertex.</param>
    /// <param name="end">The finite position of the authored end vertex.</param>
    /// <param name="sameSense">Whether the file says that the edge follows increasing curve parameters.</param>
    /// <param name="tolerance">The nonnegative finite model-space tolerance for a closed spline and its seam.</param>
    /// <returns>The directed edge parameters in the curve's parameter units and their respective vertex gaps.</returns>
    /// <remarks>
    /// Circles and ellipses use radians. A periodic span is lifted into [-2π, 2π] and coincident angles give a full turn.
    /// Open curves follow the order of the recovered parameters. Closed curves follow the sense flag.
    /// A vertex away from the support can still recover a parameter. Its gap is available for the caller to assess.
    /// </remarks>
    /// <exception cref="ArgumentException">A vertex, the tolerance, or the parameter interval on an open curve is invalid.</exception>
    /// <exception cref="NotSupportedException">The edge needs a new seam or the support cannot recover parameters.</exception>
    /// <exception cref="ArithmeticException">A parameter or gap could not be computed as a finite number.</exception>
    public static StepEdgeParameters Recover(ICurve3d curve, Point3d start, Point3d end, bool sameSense, double tolerance = 1e-6) =>
        RecoverCore(curve, start, end, singleVertex: false, sameSense, tolerance);

    /// <summary>Recovers the full interval of a circular, elliptical, or closed spline edge with one vertex entity.</summary>
    /// <param name="curve">The STEP edge support, with a full conic for a circle or ellipse.</param>
    /// <param name="vertex">The finite position of the edge's start and end vertex.</param>
    /// <param name="sameSense">Whether the authored edge follows increasing parameters.</param>
    /// <param name="tolerance">The nonnegative finite model-space tolerance for a closed spline and its seam.</param>
    /// <returns>The full directed interval in the curve's parameter units and the vertex gaps.</returns>
    /// <exception cref="ArgumentException">The vertex or tolerance is invalid, or the support is open.</exception>
    /// <exception cref="NotSupportedException">The vertex requires a new spline seam or the support cannot recover its parameter.</exception>
    /// <exception cref="ArithmeticException">A parameter or gap could not be computed as a finite number.</exception>
    public static StepEdgeParameters Recover(ICurve3d curve, Point3d vertex, bool sameSense, double tolerance = 1e-6) =>
        RecoverCore(curve, vertex, vertex, singleVertex: true, sameSense, tolerance);

    private static StepEdgeParameters RecoverCore(ICurve3d curve, Point3d start, Point3d end, bool singleVertex,
        bool sameSense, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!start.IsFinite || !end.IsFinite)
            throw new ArgumentException("The edge vertices must be finite.");
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        if (curve is Circle3d circle)
            return RecoverPeriodic(curve, circle.Frame, circle.Radius, circle.Radius, start, end, singleVertex, sameSense);
        if (curve is Ellipse3d ellipse)
            return RecoverPeriodic(curve, ellipse.Frame, ellipse.XRadius, ellipse.YRadius, start, end, singleVertex, sameSense);

        if (curve is not (Line3d or LineSegment3d or Parabola3d or Hyperbola3d) &&
            IsClosed(curve, tolerance))
            return RecoverClosed(curve, start, end, singleVertex, sameSense, tolerance);

        if (singleVertex)
            throw new ArgumentException("An edge on an open support requires two distinct vertex parameters.");
        var first = GetOpenParameter(curve, start, tolerance);
        var last = GetOpenParameter(curve, end, tolerance);
        if (first == last)
            throw new ArgumentException("Both vertices recover the same parameter on an open support.");
        return Measure(curve, start, end, first, last, (first < last) != sameSense);
    }

    private static StepEdgeParameters RecoverPeriodic(ICurve3d curve, Frame3d frame, double radiusX, double radiusY,
        Point3d start, Point3d end, bool singleVertex, bool sameSense)
    {
        if (!(radiusX > 0 && radiusY > 0))
            throw new ArgumentException("A periodic support must have positive radii.", nameof(curve));
        var first = GetConicAngle(frame, radiusX, radiusY, start);
        var last = singleVertex ? first : GetConicAngle(frame, radiusX, radiusY, end);
        if (!(double.IsFinite(first) && double.IsFinite(last)))
            throw new ArithmeticException("The vertex angle cannot be represented.");
        var turn = PeriodicParameterMath.PositiveRemainder(sameSense ? last - first : first - last, Math.Tau);
        var length = turn > 0 && turn < Math.Tau ? turn : Math.Tau;
        last = first + (sameSense ? length : -length);
        if (Math.Max(first, last) > Math.Tau)
        {
            first -= Math.Tau;
            last -= Math.Tau;
        }
        else if (Math.Min(first, last) < -Math.Tau)
        {
            first += Math.Tau;
            last += Math.Tau;
        }
        return Measure(curve, start, end, first, last, false);
    }

    internal static double GetConicAngle(Frame3d frame, double radiusX, double radiusY, Point3d point)
    {
        var local = frame.ToLocal(point);
        return PeriodicParameterMath.PositiveRemainder(Math.Atan2(local.Y / radiusY, local.X / radiusX), Math.Tau);
    }

    private static bool IsClosed(ICurve3d curve, double tolerance)
    {
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new NotSupportedException("This support has no finite parameter interval for a vertex search.");

        var start = curve.Evaluate(domain.Min);
        var limit = tolerance == 0 ? 1e-12 * (1 + start.MaximumMagnitude) : tolerance;
        return curve.Evaluate(domain.Max, SplineKnotSide.Left).OffsetFrom(start).Length < limit &&
            curve.Evaluate(domain.Evaluate(.5)).OffsetFrom(start).Length > limit;
    }

    private static StepEdgeParameters RecoverClosed(ICurve3d curve, Point3d start, Point3d end, bool singleVertex,
        bool sameSense, double tolerance)
    {
        var lowerVertex = sameSense ? start : end;
        var upperVertex = sameSense ? end : start;
        var lower = GetClosedParameter(curve, lowerVertex, curve.DomainStart, SplineKnotSide.Right, tolerance);
        if (singleVertex && lower != curve.DomainStart)
            throw new NotSupportedException("A full turn from this vertex requires a new seam on the support.");
        var upper = singleVertex ? curve.DomainEnd :
            GetClosedParameter(curve, upperVertex, curve.DomainEnd, SplineKnotSide.Left, tolerance);
        if (!(lower < upper))
            throw new NotSupportedException("The edge crosses the seam of the support.");
        return Measure(curve, start, end, sameSense ? lower : upper, sameSense ? upper : lower, false);
    }

    private static double GetClosedParameter(ICurve3d curve, Point3d vertex, double seam, SplineKnotSide side,
        double tolerance)
    {
        var drop = DropVertex(curve, vertex, tolerance);
        return drop.Point.OffsetFrom(curve.Evaluate(seam, side)).Length < tolerance ? seam : drop.Parameters.Min;
    }

    private static double GetOpenParameter(ICurve3d curve, Point3d vertex, double tolerance) => curve switch
    {
        Line3d line when line.Origin.IsFinite && line.Direction.TryNormalizeDirection(out _) =>
            line.GetFiniteProjectionParameter(vertex),
        Line3d => throw new ArgumentException("A line support must have a finite origin and a nonzero direction.", nameof(curve)),
        Parabola3d parabola => parabola.GetParameterCandidate(vertex),
        Hyperbola3d hyperbola => hyperbola.GetParameterCandidate(vertex),
        _ => DropVertex(curve, vertex, tolerance).Parameters.Min,
    };

    private static CurvePointSolution DropVertex(ICurve3d curve, Point3d vertex, double tolerance) =>
        curve.SolvePoint(vertex, new(DistanceTolerance: tolerance, SingleResult: true)) is [var drop]
            ? drop : throw new ArithmeticException("No parameter could be recovered for the edge vertex.");

    private static StepEdgeParameters Measure(ICurve3d curve, Point3d start, Point3d end, double first, double last, bool mismatch)
    {
        if (!(double.IsFinite(first) && double.IsFinite(last) && first != last))
            throw new ArithmeticException("The directed edge interval cannot be represented.");
        var startGap = curve.Evaluate(first).OffsetFrom(start).Length;
        var endGap = curve.Evaluate(last).OffsetFrom(end).Length;
        if (!(double.IsFinite(startGap) && double.IsFinite(endGap)))
            throw new ArithmeticException("The edge vertex gaps cannot be represented.");
        return new(first, last, mismatch, startGap, endGap);
    }
}
