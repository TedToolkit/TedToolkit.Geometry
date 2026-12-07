// Adapts SolidCore's eval/folded.rs, including the one-sided degree-seven Hermite construction.

using System.Diagnostics.CodeAnalysis;
using System.Numerics;

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    private const int MaximumFoldPieces = 1024;
    private const double RelativeFoldTolerance = 1e-7;

    /// <summary>Constructs the parameter curve of a spline folded across a cylinder or cone.</summary>
    /// <param name="label">The cylinder or cone defining the angle and height chart.</param>
    /// <param name="edge">The polynomial or rational spatial spline and its active interval.</param>
    /// <param name="curve">The degree-seven UV spline on the edge's original interval and direction.</param>
    /// <returns>True when a Hermite spline lifts within the relative model-space tolerance at the checked parameters.</returns>
    /// <remarks>The angular coordinate is unwrapped in radians. Each piece matches the edge's one-sided UV derivatives through order three.</remarks>
    /// <exception cref="ArgumentNullException">The label or spatial curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The cylinder or cone data, or the edge interval, is invalid.</exception>
    public static bool TryRecoverFoldedEdge(IBrepFaceLabel label, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out BSplineCurve2d? curve)
    {
        ArgumentNullException.ThrowIfNull(label);
        ValidateEdgeInterval(edge, evaluateSpatialCurve: true);
        curve = null;
        if (!TryReadFoldedSurface(label, out var surface))
            return false;
        return TryRecoverFoldedEdge(label, surface, edge, out curve, form: null, double.PositiveInfinity);
    }

    /// <summary>Constructs a folded edge's parameter curve in a cylinder or cone's spline chart.</summary>
    /// <param name="form">A cylindrical or conical form with its quarter-arc parameterization.</param>
    /// <param name="edge">The spatial spline and its active interval.</param>
    /// <param name="curve">The septic UV spline in the modeled edge's parameters.</param>
    /// <returns>True when a Hermite spline lifts within the relative model-space tolerance at the checked parameters.</returns>
    /// <remarks>Each crossed quarter line separates pieces with their own one-sided chart derivatives.</remarks>
    /// <exception cref="ArgumentNullException">The form or spatial curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge interval is invalid.</exception>
    public static bool TryRecoverFoldedEdge(SurfaceSplineForm form, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out BSplineCurve2d? curve)
    {
        ArgumentNullException.ThrowIfNull(form);
        ValidateEdgeInterval(edge, evaluateSpatialCurve: true);
        curve = null;
        return form.HasQuarterGridU && form.Label is (CylinderFaceLabel or ConeFaceLabel) &&
            TryRecoverFoldedEdge(form.Label, form.Spline, edge, out curve, form, double.PositiveInfinity);
    }

    private static bool TryReadFoldedSurface(IBrepFaceLabel label, [NotNullWhen(true)] out ISurface3d? surface)
    {
        surface = label switch
        {
            CylinderFaceLabel cylinder => new CylinderSurface3d(cylinder.Frame, cylinder.Radius),
            ConeFaceLabel cone => new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            _ => null,
        };
        return surface is not null;
    }

    private static bool TryRecoverFoldedEdge(IBrepFaceLabel label, ISurface3d surface, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out BSplineCurve2d? curve, SurfaceSplineForm? form, double limit)
    {
        curve = null;
        if (edge.Curve is not (BSplineCurve or HomogeneousBSplineCurve))
            return false;
        try
        {
            var result = new FoldedHermite(WoundAxis.FromLabel(label), surface, edge, form, limit).Build();
            if (result is null)
                return false;
            curve = result;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private sealed class FoldedHermite
    {
        private readonly WoundAxis _axis;
        private readonly ISurface3d _surface;
        private readonly SurfaceBoundaryExtent.ExtentChart _chart;
        private readonly SurfaceBoundaryEdge _edge;
        private readonly SurfaceSplineForm? _form;
        private readonly double _tolerance;

        public FoldedHermite(WoundAxis axis, ISurface3d surface, SurfaceBoundaryEdge edge, SurfaceSplineForm? form, double limit)
        {
            _axis = axis;
            _surface = surface;
            _chart = SurfaceBoundaryExtent.ExtentChart.FromSurface(surface);
            _edge = edge;
            _form = form;
            var size = 1d;
            if (edge.Curve is BSplineCurve spline)
            {
                foreach (var point in spline.ControlPoints)
                    size = Math.Max(size, point.OffsetFrom(default).MaximumMagnitude);
            }
            else if (edge.Curve is HomogeneousBSplineCurve rational)
            {
                foreach (var control in rational.ControlPoints)
                    if (control.TryGetCartesianPoint(out var point))
                        size = Math.Max(size, point.OffsetFrom(default).MaximumMagnitude);
            }
            _tolerance = Math.Min(limit, RelativeFoldTolerance * size);
        }

        public BSplineCurve2d? Build()
        {
            var breaks = ReadBreaks();
            if (breaks.Length < 2)
                return null;
            var partitions = breaks.Length - 1;
            for (var divisions = 1; divisions <= MaximumFoldPieces / partitions; divisions *= 2)
            {
                var points = new List<Point2d>(7 * partitions * divisions + 1);
                var knots = new List<double>(7 * partitions * divisions + 9);
                for (var i = 0; i < 8; i++)
                    knots.Add(breaks[0].T);
                var valid = true;
                for (var i = 1; i < breaks.Length && valid; i++)
                {
                    var a = breaks[i - 1];
                    var b = breaks[i];
                    var range = new ParameterInterval(a.T, b.T);
                    var q = _form is not null
                        ? Math.Floor(AngleNear(range.Evaluate(.5), .5 * (a.Angle + b.Angle)) / ConicSplineForm.QuarterTurn)
                        : 0;
                    for (var k = 0; k < divisions; k++)
                    {
                        var t = range.Evaluate((double)k / divisions);
                        var s = range.Evaluate((double)(k + 1) / divisions);
                        var next = k + 1 == divisions ? b.Angle : AngleNear(s, a.Angle);
                        var p = ReadJet(t, SplineKnotSide.Right, a.Angle, q);
                        var r = ReadJet(s, SplineKnotSide.Left, next, q);
                        if (points.Count != 0)
                            p = p with { Point = points[^1] };
                        var piece = Hermite(p, r, s - t);
                        if (!CheckPiece(piece, t, s))
                        {
                            valid = false;
                            break;
                        }
                        for (var j = points.Count == 0 ? 0 : 1; j < piece.Length; j++)
                            points.Add(piece[j]);
                        for (var j = 0; j < 7; j++)
                            knots.Add(s);
                        a = new(s, next, false);
                    }
                }
                if (!valid)
                    continue;
                knots.Add(breaks[^1].T);
                var curve = new BSplineCurve2d(7, points.ToArray(), knots.ToArray());
                if (Lifts(_surface, _chart, _edge.Curve, curve, _edge.Interval, _tolerance))
                    return curve;
            }
            return null;
        }

        private FoldBreak[] ReadBreaks()
        {
            var range = _edge.Interval;
            var angle = ReadAngle(range.Min);
            if (_form is { } form)
            {
                var (lo, hi) = form.Spline.DomainU;
                var parameter = ConicSplineForm.ParameterAtAngle(angle);
                angle += Math.Ceiling((lo - 1e-9 - parameter) / WoundTurn) * Math.Tau;
                if (ConicSplineForm.ParameterAtAngle(angle) > hi + 1e-9)
                    return [];
            }
            ReadOnlySpan<double> knots = _edge.Curve is BSplineCurve spline ? spline.Knots
                : ((HomogeneousBSplineCurve)_edge.Curve).Knots;
            var stops = new SortedSet<double> { range.Min, range.Max };
            foreach (var t in knots)
                if (t > range.Min && t < range.Max)
                    stops.Add(t);
            var breaks = new List<FoldBreak> { new(range.Min, angle, true) };
            var start = range.Min;
            foreach (var end in stops.Skip(1))
            {
                var interval = new ParameterInterval(start, end);
                var previous = start;
                for (var k = 1; k <= 32; k++)
                {
                    var t = interval.Evaluate(k / 32d);
                    var next = AngleNear(t, angle);
                    if (_form is not null)
                    {
                        var q0 = Math.Floor(angle / ConicSplineForm.QuarterTurn);
                        var q1 = Math.Floor(next / ConicSplineForm.QuarterTurn);
                        if (q0 != q1)
                        {
                            var boundary = Math.Max(q0, q1) * ConicSplineForm.QuarterTurn;
                            breaks.Add(new(Crossing(previous, t, angle, boundary), boundary, false));
                        }
                    }
                    previous = t;
                    angle = next;
                }
                breaks.Add(new(end, angle, true));
                start = end;
            }
            var kept = new List<FoldBreak>();
            var rounding = 1e-12 * Math.Max(1, range.Length);
            foreach (var current in breaks)
            {
                if (kept.Count > 0 && (!kept[^1].IsSourceKnot || !current.IsSourceKnot))
                {
                    var previous = kept[^1];
                    if (current.T - previous.T <= rounding ||
                        _edge.Curve.Evaluate(current.T).OffsetFrom(_edge.Curve.Evaluate(previous.T)).Length <= _tolerance)
                    {
                        if (current.IsSourceKnot)
                            kept[^1] = current;
                        continue;
                    }
                }
                kept.Add(current);
            }
            return [.. kept];
        }

        private double Crossing(double lo, double hi, double near, double boundary)
        {
            var below = near < boundary;
            for (var i = 0; i < 80; i++)
            {
                var mid = lo + (hi - lo) / 2;
                if (mid == lo || mid == hi)
                    break;
                if ((AngleNear(mid, near) < boundary) == below)
                    lo = mid;
                else
                    hi = mid;
            }
            return lo + (hi - lo) / 2;
        }

        private double AngleNear(double t, double near)
        {
            var theta = ReadAngle(t);
            return theta + WholePeriodOffset(near - theta, Math.Tau);
        }

        private double ReadAngle(double t)
        {
            var point = _axis.Frame.ToLocal(_edge.Curve.Evaluate(t));
            return ReadAngle(point);
        }

        private double ReadAngle(Point3d local)
        {
            if (!local.IsFinite || (local.X == 0 && local.Y == 0))
                throw new ArithmeticException("A folded edge reaches its axis.");
            var angle = Math.Atan2(local.Y, local.X);
            return _axis.Radius + _axis.Slope * local.Z >= 0 ? angle : Math.IEEERemainder(angle + Math.PI, Math.Tau);
        }

        private FoldJet ReadJet(double t, SplineKnotSide side, double near, double quarter)
        {
            var jet = _edge.Curve.EvaluateJet(t, side);
            var p = _axis.Frame.ToLocal(jet.Position);
            var v1 = _axis.Frame.ToLocal(jet.FirstDerivative);
            var v2 = _axis.Frame.ToLocal(jet.SecondDerivative);
            var v3 = _axis.Frame.ToLocal(jet.ThirdDerivative ?? throw new ArithmeticException("A third derivative is required."));
            var theta = ReadAngle(p);
            theta += WholePeriodOffset(near - theta, Math.Tau);
            var w = new Complex(p.X, p.Y);
            var a = new Complex(v1.X, v1.Y) / w;
            var b = new Complex(v2.X, v2.Y) / w;
            var c = new Complex(v3.X, v3.Y) / w;
            var a2 = a * a;
            var d1 = a.Imaginary;
            var d2 = (b - a2).Imaginary;
            var d3 = (c - 3 * b * a + 2 * a2 * a).Imaginary;
            var u = theta;
            if (_form is not null)
            {
                var g = Math.Tan((theta - quarter * ConicSplineForm.QuarterTurn) / 2 - Math.PI / 8);
                var g1 = (1 + g * g) / 2;
                var g2 = g * g1;
                var g3 = g1 * g1 + g * g2;
                var scale = 1 / (2 * QuarterTangent);
                u = ConicSplineForm.ParameterAtAngle(theta);
                (d1, d2, d3) = (scale * g1 * d1, scale * (g2 * d1 * d1 + g1 * d2),
                    scale * (g3 * d1 * d1 * d1 + 3 * g2 * d1 * d2 + g1 * d3));
            }
            var height = p.Z;
            if (_form is { } form)
            {
                u = SnapInDomain(u, form.Spline.DomainU);
                height = SnapInDomain(height, form.Spline.DomainV);
            }
            return new(new(u, height), new(d1, v1.Z), new(d2, v2.Z), new(d3, v3.Z));
        }

        private static double SnapInDomain(double value, (double Start, double End) domain)
        {
            var clamped = Math.Clamp(value, domain.Start, domain.End);
            return Math.Abs(clamped - value) <= 1e-12 * Math.Max(1, domain.End - domain.Start) ? clamped : value;
        }

        private bool CheckPiece(Point2d[] controls, double a, double b)
        {
            if (!(a < b) || controls.Any(p => !IsFinite(p)))
                return false;
            Span<Point2d> row = stackalloc Point2d[8];
            var range = new ParameterInterval(a, b);
            for (var i = 0; i <= 8; i++)
            {
                var f = i / 8d;
                controls.CopyTo(row);
                for (var count = row.Length - 1; count > 0; count--)
                    for (var j = 0; j < count; j++)
                        row[j] = new(double.Lerp(row[j].X, row[j + 1].X, f), double.Lerp(row[j].Y, row[j + 1].Y, f));
                var uv = _chart.WrapForEvaluation(row[0]);
                Point3d lift;
                try
                {
                    lift = _surface.Evaluate(uv.X, uv.Y);
                }
                catch (ArgumentOutOfRangeException)
                {
                    return false;
                }
                var point = _edge.Curve.Evaluate(range.Evaluate(f), i == 8 ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (!(lift.OffsetFrom(point).Length <= _tolerance))
                    return false;
            }
            return true;
        }

        private static Point2d[] Hermite(FoldJet p, FoldJet r, double h)
        {
            var h1 = h / 7;
            var h2 = h1 * h / 6;
            var h3 = h2 * h / 5;
            return [p.Point, Control(p, h1, 0, 0), Control(p, 2 * h1, h2, 0), Control(p, 3 * h1, 3 * h2, h3),
                Control(r, -3 * h1, 3 * h2, -h3), Control(r, -2 * h1, h2, 0), Control(r, -h1, 0, 0), r.Point];

            static Point2d Control(FoldJet jet, double a, double b, double c) =>
                jet.Point.Along(jet.First, a).Along(jet.Second, b).Along(jet.Third, c);
        }

        private readonly record struct FoldBreak(double T, double Angle, bool IsSourceKnot);
        private readonly record struct FoldJet(Point2d Point, Vector2d First, Vector2d Second, Vector2d Third);
    }
}
