// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore eval/query.rs::cylinder_angle_in_v and cylinder_axial_extent.

namespace TedToolkit.Geometry;

/// <summary>The measured projection of a cylindrical face's boundary onto its support axis.</summary>
/// <param name="Range">The attained minimum and maximum levels from the cylinder frame's origin.</param>
/// <param name="WithinTolerance">Whether the boundary search met the requested tolerance without reaching its work limits.</param>
public readonly record struct CylinderAxialExtent(ParameterInterval Range, bool WithinTolerance);

public sealed partial class Brep
{
    /// <summary>Determines whether the cylindrical face puts its axial parameter in U and its angular parameter in V.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the inspection of the boundary.</param>
    /// <returns>True for an axial U chart, false for the conventional chart, or null for an unreadable or noncylindrical face.</returns>
    public bool? GetCylinderAngleInV(BrepFaceId face, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)face.Index >= _faces.Length)
            return null;
        try
        {
            var entity = GetFace(face);
            return ReadHoleSupport(entity) is CylinderFaceLabel cylinder
                ? ReadCylinderAngleInV(entity, cylinder.Frame, cancellationToken) : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or IndexOutOfRangeException)
        {
            return null;
        }
    }

    /// <summary>Measures a cylindrical face's actual boundary along its support axis.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="tolerance">The finite positive distance tolerance, in model units.</param>
    /// <param name="cancellationToken">Cancels the inspection and subdivision of boundary curves.</param>
    /// <returns>The attained levels and whether they met tolerance, or null for an unreadable, noncylindrical or zero-height boundary.</returns>
    /// <remarks>Curved edges can extend beyond both endpoint vertices. The result reports an incomplete estimate when subdivision reaches its work limit.</remarks>
    public CylinderAxialExtent? GetCylinderAxialExtent(BrepFaceId face, double tolerance,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if ((uint)face.Index >= _faces.Length || !(tolerance > 0 && double.IsFinite(tolerance)))
            return null;
        try
        {
            var entity = GetFace(face);
            return ReadHoleSupport(entity) is CylinderFaceLabel cylinder
                ? ReadCylinderAxialExtent(entity, cylinder.Frame, tolerance, cancellationToken) : null;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or IndexOutOfRangeException)
        {
            return null;
        }
    }

    private bool? ReadCylinderAngleInV(BrepFace face, Frame3d frame, CancellationToken token)
    {
        const double near = 1e-6;
        if (!frame.XAxis.Cross(frame.YAxis).TryNormalizeDirection(out var axis))
            return null;

        try
        {
            var mid = (face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds).Midpoint;
            var (_, du, dv) = face.Surface.EvaluateWithDerivatives(mid.X, mid.Y);
            var uAxial = du.Dot(axis);
            var vAxial = dv.Dot(axis);
            var uPerpendicular = du.Subtract(axis.Scale(uAxial)).Length;
            var vPerpendicular = dv.Subtract(axis.Scale(vAxial)).Length;
            if (double.IsFinite(uAxial) && double.IsFinite(vAxial) &&
                double.IsFinite(uPerpendicular) && double.IsFinite(vPerpendicular))
            {
                if (Math.Abs(uAxial) > uPerpendicular && vPerpendicular > Math.Abs(vAxial))
                    return true;
                if (Math.Abs(vAxial) > vPerpendicular && uPerpendicular > Math.Abs(uAxial))
                    return false;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            // An unreadable derivative leaves the axial boundary pcurves available.
        }

        var uses = ReadCylinderBoundaryUses(face);
        var axial = new HashSet<int>();
        foreach (var (index, count) in uses)
        {
            token.ThrowIfCancellationRequested();
            if (count >= 2)
            {
                axial.Add(index);
                continue;
            }
            try
            {
                var edge = _edges[index];
                var first = edge.Curve.Evaluate(edge.Interval.Min);
                var last = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
                var delta = last.OffsetFrom(first);
                var length = delta.Dot(axis);
                if (first.IsFinite && last.IsFinite && delta.Subtract(axis.Scale(length)).Length <= near && Math.Abs(length) > near)
                    axial.Add(index);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                // An edge whose endpoints cannot be read cannot establish an axial direction.
            }
        }

        var reachU = 0d;
        var reachV = 0d;
        var seen = false;
        foreach (var loop in face.Loops)
        {
            var boundary = GetLoop(loop);
            for (var i = 0; i < boundary.TrimCount; i++)
            {
                token.ThrowIfCancellationRequested();
                var trim = boundary.GetTrim(i);
                if (trim.Edge is not { } edge || !axial.Contains(edge.Index))
                    continue;
                if (ReadCylinderParameterSpans(trim.ParameterCurve) is not { } spans)
                    return null;
                reachU = Math.Max(reachU, spans.U);
                reachV = Math.Max(reachV, spans.V);
                seen = true;
            }
        }
        return seen && reachU > reachV;
    }

    private static (double U, double V)? ReadCylinderParameterSpans(ICurve3d? curve)
    {
        while (curve is BoundedUvCurve bounded)
            curve = bounded.Source;

        var loU = double.PositiveInfinity;
        var loV = double.PositiveInfinity;
        var hiU = double.NegativeInfinity;
        var hiV = double.NegativeInfinity;
        switch (curve)
        {
            case BSplineCurve2d spline:
                foreach (var control in spline.ControlPoints)
                    if (!Include(control))
                        return null;
                break;
            case HomogeneousBSplineCurve2d spline:
                foreach (var control in spline.ControlPoints)
                    if (!(control.Weight > 0 && double.IsFinite(control.Weight)) ||
                        !Include(new(control.Numerator.X / control.Weight, control.Numerator.Y / control.Weight)))
                        return null;
                break;
            case BSplineCurve spline:
                foreach (var control in spline.ControlPoints)
                    if (!Include(new(control.X, control.Y)))
                        return null;
                break;
            case HomogeneousBSplineCurve spline:
                foreach (var control in spline.ControlPoints)
                    if (!(control.Weight > 0) || !control.TryGetCartesianPoint(out var point) || !Include(new(point.X, point.Y)))
                        return null;
                break;
            case LineSegment3d line:
                if (!Include(new(line.Start.X, line.Start.Y)) || !Include(new(line.End.X, line.End.Y)))
                    return null;
                break;
            default:
                return null;
        }
        var width = hiU - loU;
        var height = hiV - loV;
        return double.IsFinite(width) && double.IsFinite(height) ? (width, height) : null;

        bool Include(Point2d point)
        {
            if (!point.IsFinite)
                return false;
            loU = Math.Min(loU, point.X);
            loV = Math.Min(loV, point.Y);
            hiU = Math.Max(hiU, point.X);
            hiV = Math.Max(hiV, point.Y);
            return true;
        }
    }

    private SortedDictionary<int, int> ReadCylinderBoundaryUses(BrepFace face)
    {
        var uses = new SortedDictionary<int, int>();
        foreach (var loop in face.Loops)
            foreach (var edge in GetLoop(loop).Edges)
                uses[edge.Edge.Index] = uses.GetValueOrDefault(edge.Edge.Index) + 1;
        return uses;
    }

    // The hole inspection gives complete circular rims precedence over chart-dependent height.
    private ParameterInterval? ReadCylinderCircularRimExtent(BrepFace face, CylinderFaceLabel cylinder)
    {
        var uses = ReadCylinderBoundaryUses(face);
        if (uses.Count != 3 || uses.Values.Count(count => count == 2) != 1)
            return null;
        var origin = cylinder.Frame.Origin;
        var axis = cylinder.Frame.ZAxis;
        var lo = double.PositiveInfinity;
        var hi = double.NegativeInfinity;
        foreach (var (index, count) in uses)
        {
            if (count == 2)
                continue;
            var edge = _edges[index];
            if (count != 1 || edge.StartVertex is null || edge.StartVertex != edge.EndVertex)
                return null;
            var circle = (edge.CurveLabel ?? edge.Curve) switch
            {
                Circle3d analytic => analytic,
                CircularArc3d arc => arc.Circle,
                _ => default,
            };
            if (!(circle.Radius > 0) || Math.Abs(circle.Radius - cylinder.Radius) > HoleBoundaryTolerance)
                return null;
            var delta = circle.Center.OffsetFrom(origin);
            var height = delta.Dot(axis);
            if (!double.IsFinite(height) || delta.Subtract(axis.Scale(height)).Length > HoleBoundaryTolerance ||
                circle.Frame.ZAxis.Cross(axis).Length > HoleBoundaryTolerance)
                return null;
            lo = Math.Min(lo, height);
            hi = Math.Max(hi, height);
        }
        return lo < hi ? new(lo, hi) : null;
    }

    private CylinderAxialExtent? ReadCylinderAxialExtent(BrepFace face, Frame3d frame, double tolerance, CancellationToken token)
    {
        if (!frame.Origin.IsFinite || !frame.XAxis.Cross(frame.YAxis).TryNormalizeDirection(out var axis))
            return null;
        var uses = ReadCylinderBoundaryUses(face);
        if (uses.Count == 0)
            return null;
        var search = new CylinderHeightSearch(frame.Origin, axis, tolerance, token);
        foreach (var index in uses.Keys)
        {
            token.ThrowIfCancellationRequested();
            if (!search.AddEdge(_edges[index]))
                return null;
        }
        return search.Finish();
    }

    private sealed class CylinderHeightSearch(Point3d origin, Vector3d axis, double tolerance, CancellationToken token)
    {
        private const int MaximumHalvings = 52;
        private const int MaximumPieces = 1 << 14;
        private const int MaximumTraceDepth = 16;
        private const int MaximumTracePoints = 4096;
        private const int MaximumKnots = 1 << 18;
        private const double MaximumCoordinate = 1e12;
        private const double MinimumNormalWeight = 2.2250738585072014e-308;

        private readonly List<List<RoundedSplineControl[]>> _splines = [];
        private readonly List<BrepEdge> _traces = [];
        private double _lo = double.PositiveInfinity;
        private double _hi = double.NegativeInfinity;
        private double _minWitnessUpper = double.PositiveInfinity;
        private double _maxWitnessLower = double.NegativeInfinity;
        private bool _withinTolerance = true;

        internal bool AddEdge(BrepEdge edge)
        {
            var curve = edge.Curve;
            var range = edge.Interval;
            if (curve is null || range.IsInitial || !double.IsFinite(range.Min) || !double.IsFinite(range.Max) || range.Min > range.Max)
                return false;
            switch (curve)
            {
                case Line3d or LineSegment3d:
                    return Observe(curve.Evaluate(range.Min)) && Observe(curve.Evaluate(range.Max, SplineKnotSide.Left));
                case Polyline3d polyline:
                    return AddPolyline(polyline, range);
                case Circle3d circle:
                    return AddConic(circle.Frame, circle.Radius, circle.Radius, range);
                case CircularArc3d arc:
                    return AddConic(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius, range);
                case Ellipse3d ellipse:
                    return AddConic(ellipse.Frame, ellipse.XRadius, ellipse.YRadius, range);
                case EllipticalArc3d arc:
                    return AddConic(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius,
                        new(arc.StartAngleRadians + arc.SweepRadians * range.Min, arc.StartAngleRadians + arc.SweepRadians * range.Max));
                case BSplineCurve or HomogeneousBSplineCurve:
                    return AddSpline(curve, range);
                case SurfaceIsoCurve3d iso:
                    return AddSpline(iso.ToBSplineCurve(), range);
                case SurfaceIntersectionCurve3d or CurveOnSurface:
                    _traces.Add(edge);
                    return true;
                default:
                    return false;
            }
        }

        internal CylinderAxialExtent? Finish()
        {
            foreach (var pieces in _splines)
                if (!RefineSpline(pieces))
                    return null;
            foreach (var edge in _traces)
                if (!RefineTrace(edge))
                    return null;
            return double.IsFinite(_lo) && double.IsFinite(_hi) && _lo < _hi
                ? new(new(_lo, _hi), _withinTolerance) : null;
        }

        private bool AddPolyline(Polyline3d curve, ParameterInterval range)
        {
            var lo = Math.Clamp(range.Min, curve.DomainStart, curve.DomainEnd);
            var hi = Math.Clamp(range.Max, curve.DomainStart, curve.DomainEnd);
            if (!Observe(curve.Evaluate(lo)) || !Observe(curve.Evaluate(hi, SplineKnotSide.Left)))
                return false;
            for (var i = (int)Math.Floor(lo) + 1; i < curve.Points.Length && i < hi; i++)
                if (!Observe(curve.Points[i]))
                    return false;
            return true;
        }

        private bool AddConic(Frame3d frame, double radiusU, double radiusV, ParameterInterval range)
        {
            var offset = frame.Origin.OffsetFrom(origin).Dot(axis);
            var a = radiusU * frame.XAxis.Dot(axis);
            var b = radiusV * frame.YAxis.Dot(axis);
            if (!double.IsFinite(offset) || !double.IsFinite(a) || !double.IsFinite(b))
                return false;
            if (range.Length >= Math.Tau)
            {
                var amplitude = double.Hypot(a, b);
                return Observe(offset - amplitude) && Observe(offset + amplitude);
            }
            if (!Evaluate(range.Min) || !Evaluate(range.Max))
                return false;
            if (a != 0 || b != 0)
            {
                var phase = Math.Atan2(b, a);
                if (!Station(phase) || !Station(phase + Math.PI))
                    return false;
            }
            return true;

            bool Station(double angle)
            {
                var shift = (angle - range.Min) % Math.Tau;
                if (shift < 0)
                    shift += Math.Tau;
                return !double.IsFinite(shift) || shift >= range.Length || Evaluate(range.Min + shift);
            }

            bool Evaluate(double parameter)
            {
                var (sin, cos) = Math.SinCos(parameter);
                return Observe(offset + a * cos + b * sin);
            }
        }

        private bool AddSpline(ICurve3d curve, ParameterInterval range)
        {
            if (range.Length == 0)
                return Observe(curve.Evaluate(range.Min));
            if (!WithinSplineLimits(curve))
                return false;
            var lo = Math.Max(curve.DomainStart, range.Min);
            var hi = Math.Min(curve.DomainEnd, range.Max);
            if (!(lo < hi) || !CertifiedCurveSegments.TryReadProfile(curve, new(lo, hi), out var pieces) || pieces.Count == 0)
                return false;
            foreach (var piece in pieces)
            {
                token.ThrowIfCancellationRequested();
                if (piece.Length == 0 || !Observe(Height(piece[0])) || !Observe(Height(piece[^1])))
                    return false;
            }
            _splines.Add(pieces);
            return true;
        }

        private static bool WithinSplineLimits(ICurve3d curve)
        {
            switch (curve)
            {
                case BSplineCurve spline:
                    if (!ValidKnots(spline.Degree, spline.Knots))
                        return false;
                    foreach (var point in spline.ControlPoints)
                        if (!ValidPoint(point))
                            return false;
                    foreach (var weight in spline.Weights)
                        if (!(weight >= MinimumNormalWeight && double.IsFinite(weight)))
                            return false;
                    return true;
                case HomogeneousBSplineCurve spline:
                    if (!ValidKnots(spline.Degree, spline.Knots))
                        return false;
                    foreach (var control in spline.ControlPoints)
                        if (!(control.Weight >= MinimumNormalWeight && double.IsFinite(control.Weight)) ||
                            !control.TryGetCartesianPoint(out var point) || !ValidPoint(point))
                            return false;
                    return true;
                default:
                    return false;
            }

            static bool ValidPoint(Point3d point) => point.IsFinite && point.MaximumMagnitude <= MaximumCoordinate;
            static bool ValidKnots(int degree, ReadOnlySpan<double> knots)
            {
                if (degree is < 1 or > 16 || (long)knots.Length + 2 * degree > MaximumKnots)
                    return false;
                var run = 1;
                for (var i = degree + 1; i < knots.Length - degree - 1; i++)
                {
                    run = knots[i] == knots[i - 1] ? run + 1 : 1;
                    if (run > degree && knots[i] > knots[degree] && knots[i] < knots[knots.Length - degree - 1])
                        return false;
                }
                return true;
            }
        }

        private bool RefineSpline(List<RoundedSplineControl[]> pieces)
        {
            var pending = new Stack<(RoundedSplineControl[] Controls, int Depth)>();
            foreach (var piece in pieces)
            {
                if (!TryHull(piece, out var heights))
                    return false;
                if (NeedsRefinement(heights))
                    pending.Push((piece, 0));
            }

            var halves = 0;
            while (pending.TryPop(out var cell))
            {
                token.ThrowIfCancellationRequested();
                if (!TryHull(cell.Controls, out var heights))
                    return false;
                if (!NeedsRefinement(heights))
                    continue;
                if (cell.Depth >= MaximumHalvings || halves >= MaximumPieces)
                {
                    _withinTolerance = false;
                    continue;
                }
                halves++;
                var (left, right) = BSplineSurface.BisectControlGrid(cell.Controls, cell.Controls.Length - 1, 0, alongU: true);
                if (!Observe(Height(left[^1])) || !TryHull(left, out var low) || !TryHull(right, out var high))
                    return false;
                var takeLeft = NeedsRefinement(low);
                var takeRight = NeedsRefinement(high);
                if (takeLeft && takeRight)
                {
                    if (Excess(low) >= Excess(high))
                    {
                        pending.Push((right, cell.Depth + 1));
                        pending.Push((left, cell.Depth + 1));
                    }
                    else
                    {
                        pending.Push((left, cell.Depth + 1));
                        pending.Push((right, cell.Depth + 1));
                    }
                }
                else if (takeLeft)
                    pending.Push((left, cell.Depth + 1));
                else if (takeRight)
                    pending.Push((right, cell.Depth + 1));
            }
            return true;
        }

        private bool TryHull(RoundedSplineControl[] controls, out RoundedInterval hull)
        {
            hull = new(double.PositiveInfinity, double.NegativeInfinity);
            foreach (var control in controls)
            {
                var height = Height(control);
                if (!height.IsFinite)
                    return false;
                hull = hull.Hull(height);
            }
            return hull.IsFinite;
        }

        private RoundedInterval Height(RoundedSplineControl control) => control.Weight.Low > 0
            ? (control.Project() - new RoundedVector3d(origin)).Dot(new(axis)) : RoundedInterval.Whole;

        private bool NeedsRefinement(RoundedInterval hull) =>
            hull.Low < _minWitnessUpper - tolerance || hull.High > _maxWitnessLower + tolerance;

        private double Excess(RoundedInterval hull) =>
            Math.Max(_minWitnessUpper - hull.Low, hull.High - _maxWitnessLower);

        private bool RefineTrace(BrepEdge edge)
        {
            var curve = edge.Curve;
            var first = curve.Evaluate(edge.Interval.Min);
            var last = curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            if (!Observe(first) || !Observe(last))
                return false;
            var turn = Math.Cos(Math.Tau / 20);
            var accepted = 1;
            var pending = new Stack<(double A, Point3d First, double B, Point3d Last, int Depth)>();
            pending.Push((edge.Interval.Min, first, edge.Interval.Max, last, 0));
            while (pending.TryPop(out var cell))
            {
                token.ThrowIfCancellationRequested();
                var midpoint = .5 * (cell.A + cell.B);
                var point = curve.Evaluate(midpoint);
                if (!Observe(point))
                    return false;
                var chord = cell.Last.OffsetFrom(cell.First);
                var length = chord.Length;
                var offset = point.OffsetFrom(cell.First);
                var sag = length > 0 ? offset.Cross(chord).Length / length : offset.Length;
                var bent = HasTraceTurn(curve, cell.A, cell.B, turn);
                if (!double.IsFinite(sag))
                    return false;
                if (sag > tolerance || bent || cell.Depth == 0 && length <= tolerance)
                {
                    if (cell.Depth < MaximumTraceDepth && accepted + pending.Count < MaximumTracePoints)
                    {
                        pending.Push((midpoint, point, cell.B, cell.Last, cell.Depth + 1));
                        pending.Push((cell.A, cell.First, midpoint, point, cell.Depth + 1));
                        continue;
                    }
                    _withinTolerance = false;
                }
                accepted++;
            }
            return true;
        }

        private static bool HasTraceTurn(ICurve3d curve, double a, double b, double turn)
        {
            try
            {
                var left = curve.EvaluateJet(a, SplineKnotSide.Right).FirstDerivative;
                var right = curve.EvaluateJet(b, SplineKnotSide.Left).FirstDerivative;
                return !left.TryNormalizeDirection(out var x) || !right.TryNormalizeDirection(out var y) || x.Dot(y) < turn;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }

        private bool Observe(Point3d point) =>
            point.IsFinite && Observe(point.OffsetFrom(origin).Dot(axis));

        private bool Observe(double height) => Observe((RoundedInterval)height);

        private bool Observe(RoundedInterval height)
        {
            if (!height.IsFinite)
                return false;
            var attained = .5 * height.Low + .5 * height.High;
            _lo = Math.Min(_lo, attained);
            _hi = Math.Max(_hi, attained);
            _minWitnessUpper = Math.Min(_minWitnessUpper, height.High);
            _maxWitnessLower = Math.Max(_maxWitnessLower, height.Low);
            return true;
        }
    }
}
