// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts WR-680 in solidcore/src/intersect/surface_drop_lib/cylinder_section.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceParameterCurves
{
    private const double CylinderTrimOnSurfaceRelative = 1e-10;
    private const double CylinderTrimParameterZero = 1.2e-8;
    private const double CylinderTrimPole = 1e-5 / 10;
    private const double CylinderTrimCrossingEnd = 1e-9;
    private const int CylinderTrimCrossingSamples = 32;
    private const int CylinderTrimCheckSamples = 8;
    private const int CylinderTrimMaxHalvings = 8;
    private const int CylinderTrimBisections = 80;

    private static bool TryRecoverCylinderSection(SurfaceSplineForm form, SurfaceBoundaryEdge edge,
        [NotNullWhen(true)] out ICurve2d? curve)
    {
        curve = null;
        return form.Label is CylinderFaceLabel cylinder &&
            TryRecoverCylinderSection(cylinder.Frame, form.Spline, form.ModeledDomain, edge, out curve);
    }

    /// <summary>Recovers the exact cylinder-section trim in an existing spline chart.</summary>
    /// <remarks>The carrier must already be known to be a cylinder. The lift is checked on its given net.</remarks>
    internal static bool TryRecoverCylinderSection(Frame3d frame, BSplineSurface surface, Bounds2d domain,
        SurfaceBoundaryEdge edge, [NotNullWhen(true)] out ICurve2d? curve)
    {
        curve = null;
        try
        {
            var spatial = edge.Curve switch
            {
                HomogeneousBSplineCurve homogeneous => homogeneous,
                BSplineCurve spline => HomogeneousBSplineCurve.FromCartesianCurve(spline),
                _ => null,
            };
            if (spatial is null || !CylinderTrimSection.TryRead(frame, surface, out var section) ||
                !TryMakeCylinderTrimPieces(section, spatial, edge.Interval, out var pieces))
                return false;

            var uvTolerance = CylinderTrimParameterZero * (1 + Math.Min(domain.U.Length, domain.V.Length));
            var result = JoinCylinderTrimPieces(pieces, domain, uvTolerance);
            if (result is null)
                return false;

            var worst = 0d;
            var size = section.Radius;
            foreach (var piece in pieces)
            {
                for (var i = 0; i <= CylinderTrimCheckSamples; i++)
                {
                    var t = piece.Start + (piece.End - piece.Start) * ((double)i / CylinderTrimCheckSamples);
                    var side = t == result.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var uv = result.Evaluate(t, side);
                    if (!domain.Contains(uv, uvTolerance))
                        return false;
                    // The native drop enables spline continuation before checking the lifted trim.
                    var onSurface = surface.EvaluateForTrim(uv).Point;
                    var onCurve = edge.Curve.Evaluate(t, side);
                    var gap = Math.Sqrt(onSurface.OffsetFrom(onCurve).LengthSquared);
                    if (!double.IsFinite(gap))
                        return false;
                    worst = Math.Max(worst, gap);
                    size = Math.Max(size, Math.Sqrt(onCurve.OffsetFrom(default).LengthSquared) + section.Radius);
                }
            }
            if (worst > CylinderTrimOnSurfaceRelative * (1 + size))
                return false;
            curve = result;
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return false;
        }
    }

    private static bool TryMakeCylinderTrimPieces(CylinderTrimSection section, HomogeneousBSplineCurve curve,
        ParameterInterval interval, out List<CylinderTrimPiece> pieces)
    {
        pieces = [];
        var control = curve.ControlPoints;
        foreach (var point in control)
            if (!(point.Weight > 0))
                return false;

        var knots = curve.Knots;
        var degree = curve.Degree;
        var lo = curve.DomainStart;
        var hi = curve.DomainEnd;
        var slack = 1e-12 * (1 + Math.Abs(hi - lo));
        if (!(interval.Min < interval.Max && interval.Min >= lo - slack && interval.Max <= hi + slack))
            return false;
        var start = Math.Max(interval.Min, lo);
        var end = Math.Min(interval.Max, hi);
        var near = 1e-12 * (end - start);
        var knotBreaks = new List<double> { start };
        foreach (var knot in knots)
            if (knot > start + near && knot < end - near && knot > knotBreaks[^1] + near)
                knotBreaks.Add(knot);
        knotBreaks.Add(end);

        var breaks = new List<double> { start };
        for (var i = 1; i < knotBreaks.Count; i++)
        {
            var a = knotBreaks[i - 1];
            var b = knotBreaks[i];
            var span = CylinderTrimSpan(knots, degree, control.Length - 1, a, b);
            var bezier = CylinderTrimBezier(control, knots, degree, span, a, b);
            if (bezier is null)
                return false;
            var crossings = section.Crossings(bezier, a, b);
            crossings.Sort();
            var kept = new List<double> { a };
            foreach (var crossing in crossings)
            {
                var pole = IsCylinderTrimPole(control, knots, degree, span, kept[^1], crossing);
                if (!pole.HasValue)
                    return false;
                if (!pole.Value)
                    kept.Add(crossing);
            }
            while (kept.Count > 1)
            {
                var pole = IsCylinderTrimPole(control, knots, degree, span, kept[^1], b);
                if (!pole.HasValue)
                    return false;
                if (!pole.Value)
                    break;
                kept.RemoveAt(kept.Count - 1);
            }
            for (var j = 1; j < kept.Count; j++)
                breaks.Add(kept[j]);
            breaks.Add(b);
        }

        var pending = new Stack<(double Start, double End, int Halvings)>();
        for (var i = breaks.Count - 1; i > 0; i--)
            pending.Push((breaks[i - 1], breaks[i], 0));
        while (pending.TryPop(out var item))
        {
            var span = CylinderTrimSpan(knots, degree, control.Length - 1, item.Start, item.End);
            var bezier = CylinderTrimBezier(control, knots, degree, span, item.Start, item.End);
            if (bezier is null)
                return false;
            if (section.TryMap(bezier, out var segment, out var uv))
                pieces.Add(new(item.Start, item.End, segment, uv));
            else
            {
                if (item.Halvings >= CylinderTrimMaxHalvings)
                    return false;
                var middle = 0.5 * (item.Start + item.End);
                if (!(item.Start < middle && middle < item.End))
                    return false;
                pending.Push((middle, item.End, item.Halvings + 1));
                pending.Push((item.Start, middle, item.Halvings + 1));
            }
        }
        return true;
    }

    private static bool? IsCylinderTrimPole(ReadOnlySpan<HomogeneousPoint3d> controls, ReadOnlySpan<double> knots,
        int degree, int span, double start, double end)
    {
        var bezier = CylinderTrimBezier(controls, knots, degree, span, start, end);
        if (bezier is null || !bezier[0].TryGetCartesianPoint(out var origin))
            return null;
        foreach (var control in bezier)
        {
            if (!control.TryGetCartesianPoint(out var point))
                return null;
            if (!(point.OffsetFrom(origin).LengthSquared <= CylinderTrimPole * CylinderTrimPole))
                return false;
        }
        return true;
    }

    private static int CylinderTrimSpan(ReadOnlySpan<double> knots, int degree, int last, double start, double end)
    {
        var mid = 0.5 * (start + end);
        for (var i = degree; i <= last; i++)
            if (knots[i] < knots[i + 1] && knots[i] <= mid && mid <= knots[i + 1])
                return i;
        return -1;
    }

    // cylinder_section.rs::{blossom,bezier}. Each control evaluates the blossom at its endpoint arguments.
    private static HomogeneousPoint3d[]? CylinderTrimBezier(ReadOnlySpan<HomogeneousPoint3d> controls,
        ReadOnlySpan<double> knots, int degree, int span, double start, double end)
    {
        if (span < degree)
            return null;
        var first = span - degree;
        var result = new HomogeneousPoint3d[degree + 1];
        var work = new HomogeneousPoint3d[degree + 1];
        for (var control = 0; control <= degree; control++)
        {
            controls.Slice(first, degree + 1).CopyTo(work);
            for (var level = 1; level <= degree; level++)
            {
                var t = level <= degree - control ? start : end;
                for (var i = degree; i >= level; i--)
                {
                    var lo = knots[first + i];
                    var hi = knots[first + i + degree + 1 - level];
                    if (hi <= lo)
                        return null;
                    var a = (t - lo) / (hi - lo);
                    var b = 1 - a;
                    var previous = work[i - 1];
                    var current = work[i];
                    work[i] = new(previous.Numerator.Scale(b).Add(current.Numerator.Scale(a)),
                        b * previous.Weight + a * current.Weight);
                }
            }
            result[control] = work[degree];
        }
        return result;
    }

    private static double CylinderTrimCasteljau(double[] controls, double parameter)
    {
        var work = (double[])controls.Clone();
        for (var level = 1; level < work.Length; level++)
            for (var i = 0; i < work.Length - level; i++)
                work[i] = (1 - parameter) * work[i] + parameter * work[i + 1];
        return work[0];
    }

    private static double[] MultiplyCylinderTrimBernstein(double[] first, double[] second)
    {
        var degree = first.Length - 1;
        var product = new double[2 * degree + 1];
        for (var i = 0; i < first.Length; i++)
        {
            for (var j = 0; j < second.Length; j++)
            {
                var factor = Binomial(degree, i) * Binomial(degree, j) / Binomial(2 * degree, i + j);
                product[i + j] += factor * first[i] * second[j];
            }
        }
        return product;

        static double Binomial(int degree, int order)
        {
            var coefficient = 1d;
            for (var i = 0; i < order; i++)
                coefficient = coefficient * (degree - i) / (i + 1);
            return coefficient;
        }
    }

    private readonly record struct CylinderTrimPiece(double Start, double End, int Segment, HomogeneousPoint2d[] Controls);

    private static HomogeneousBSplineCurve2d? JoinCylinderTrimPieces(List<CylinderTrimPiece> pieces,
        Bounds2d domain, double tolerance)
    {
        if (pieces.Count == 0)
            return null;
        var degree = pieces[0].Controls.Length - 1;
        if (degree == 0)
            return null;

        var knots = new List<double>();
        var points = new List<Point2d>();
        var weights = new List<double>();
        AddKnots(pieces[0].Start, degree + 1);
        var previous = default(HomogeneousPoint2d);
        var previousSegment = 0;
        for (var i = 0; i < pieces.Count; i++)
        {
            var piece = pieces[i];
            if (piece.Controls.Length != degree + 1 || i != 0 && Math.Abs(previousSegment - piece.Segment) > 1)
                return null;

            var scale = i == 0 ? 1 : previous.Weight / piece.Controls[0].Weight;
            for (var j = i == 0 ? 0 : 1; j < piece.Controls.Length; j++)
            {
                var control = piece.Controls[j];
                var weight = control.Weight * scale;
                points.Add(new(control.Numerator.X * scale / weight, control.Numerator.Y * scale / weight));
                weights.Add(weight);
            }
            var last = piece.Controls[^1];
            previous = new(new(last.Numerator.X * scale, last.Numerator.Y * scale), last.Weight * scale);
            previousSegment = piece.Segment;
            AddKnots(piece.End, i == pieces.Count - 1 ? degree + 1 : degree);
        }

        // Piece ends move onto the modeled box only within the pinned UV roundoff allowance.
        for (var i = 0; i < points.Count; i += degree)
        {
            var point = points[i];
            if (!domain.Contains(point, tolerance))
                return null;
            points[i] = new(Math.Clamp(point.X, domain.Min.X, domain.Max.X),
                Math.Clamp(point.Y, domain.Min.Y, domain.Max.Y));
        }
        if (points.Max(point => point.X) - points.Min(point => point.X) <= tolerance ||
            points.Max(point => point.Y) - points.Min(point => point.Y) <= tolerance)
            return null;

        var maxWeight = weights.Max();
        if (!(maxWeight > 0 && double.IsFinite(maxWeight)))
            return null;
        var controls = new HomogeneousPoint2d[points.Count];
        for (var i = 0; i < controls.Length; i++)
        {
            var weight = weights[i] / maxWeight;
            if (!(weight is >= 1e-3 and <= 100))
                return null;
            controls[i] = new(new(points[i].X * weight, points[i].Y * weight), weight);
        }
        return new(degree, controls, knots.ToArray());

        void AddKnots(double parameter, int count)
        {
            for (var j = 0; j < count; j++)
                knots.Add(parameter);
        }
    }

    private sealed class CylinderTrimSection(Point3d origin, Vector3d axis, Vector3d firstAxis, bool swap)
    {
        private readonly Vector3d _secondAxis = axis.Cross(firstAxis);
        private readonly List<CylinderTrimArc> _arcs = [];
        private readonly List<Point2d> _joints = [];
        private double _linearStart;
        private double _heightStart;
        private double _linearScale;

        internal double Radius { get; private set; }

        internal static bool TryRead(Frame3d frame, BSplineSurface form, [NotNullWhen(true)] out CylinderTrimSection? section)
        {
            section = null;
            var swap = form.DegreeU == 1;
            var circleDegree = swap ? form.DegreeV : form.DegreeU;
            var linearDegree = swap ? form.DegreeU : form.DegreeV;
            var circleCount = swap ? form.ControlPointCountV : form.ControlPointCountU;
            var linearCount = swap ? form.ControlPointCountU : form.ControlPointCountV;
            if (circleDegree != 2 || linearDegree != 1 || linearCount != 2 ||
                !TryUnitize(frame.ZAxis, out var axis) ||
                !TryUnitize(frame.XAxis.Subtract(axis.Scale(frame.XAxis.Dot(axis))), out var firstAxis))
                return false;

            var circleKnots = swap ? form.KnotsV : form.KnotsU;
            var linearKnots = swap ? form.KnotsU : form.KnotsV;
            var result = new CylinderTrimSection(frame.Origin, axis, firstAxis, swap);
            var row = new HomogeneousPoint3d[circleCount];
            var lastHeight = 0d;
            for (var i = 0; i < circleCount; i++)
            {
                var first = Control(i, 0);
                var last = Control(i, 1);
                if (Math.Abs(first.Weight - last.Weight) > 1e-12 * Math.Abs(first.Weight) || first.Weight <= 0)
                    return false;
                row[i] = first;
                if (i == 0)
                    lastHeight = Height(last);
            }

            result._heightStart = Height(row[0]);
            result._linearStart = linearKnots[1];
            if (lastHeight == result._heightStart || linearKnots[2] <= result._linearStart)
                return false;
            result._linearScale = (linearKnots[2] - result._linearStart) / (lastHeight - result._heightStart);
            for (var span = 2; span < circleCount; span++)
            {
                var lo = circleKnots[span];
                var hi = circleKnots[span + 1];
                if (lo >= hi)
                    continue;
                var bezier = CylinderTrimBezier(row, circleKnots, 2, span, lo, hi);
                if (bezier is not [var a, var b, var c] || a.Weight <= 0 || b.Weight <= 0 || c.Weight <= 0)
                    return false;
                var first = InPlane(a);
                var middle = InPlane(b);
                var last = InPlane(c);
                if (!CylinderTrimArc.TryCreate(lo, hi, first, middle, last, (a.Weight, b.Weight, c.Weight), out var arc))
                    return false;
                result._joints.Add(first);
                result._arcs.Add(arc);
                if (span == circleCount - 1)
                    result._joints.Add(last);
            }
            if (result._arcs.Count == 0)
                return false;
            var point = result._joints[0];
            result.Radius = double.Hypot(point.X, point.Y);
            if (!(result.Radius > 0))
                return false;
            for (var i = 1; i < result._joints.Count;)
            {
                if (SameJoint(result._joints[i - 1], result._joints[i]))
                    result._joints.RemoveAt(i);
                else
                    i++;
            }
            if (result._joints.Count > 1 && SameJoint(result._joints[0], result._joints[^1]))
                result._joints.RemoveAt(result._joints.Count - 1);
            section = result;
            return true;

            bool SameJoint(Point2d a, Point2d b) => double.Hypot(a.X - b.X, a.Y - b.Y) <= 1e-12 * result.Radius;

            Point2d InPlane(HomogeneousPoint3d point)
            {
                var local = result.Local(point);
                return new(local.X / local.Weight, local.Y / local.Weight);
            }

            double Height(HomogeneousPoint3d point) => result.Local(point).Height / point.Weight;

            HomogeneousPoint3d Control(int circle, int linear)
            {
                var index = swap ? linear * form.ControlPointCountV + circle : circle * form.ControlPointCountV + linear;
                var weight = form.Weights.IsEmpty ? 1 : form.Weights[index];
                return new(form.ControlPoints[index].OffsetFrom(default).Scale(weight), weight);
            }
        }

        private static bool TryUnitize(Vector3d value, out Vector3d unit)
        {
            var squared = value.LengthSquared;
            unit = Math.Abs(squared - 1) > 1e-24 ? value.Divide(Math.Sqrt(squared)) : value;
            return squared >= 1e-24 && unit.IsFinite;
        }

        private (double X, double Y, double Height, double Weight) Local(HomogeneousPoint3d point)
        {
            var offset = point.Numerator.Subtract(origin.OffsetFrom(default).Scale(point.Weight));
            return (offset.Dot(firstAxis), offset.Dot(_secondAxis), offset.Dot(axis), point.Weight);
        }

        internal List<double> Crossings(HomogeneousPoint3d[] controls, double start, double end)
        {
            var crossings = new List<double>();
            var local = controls.Select(Local).ToArray();
            foreach (var joint in _joints)
            {
                var across = local.Select(point => joint.X * point.Y - joint.Y * point.X).ToArray();
                var along = local.Select(point => joint.X * point.X + joint.Y * point.Y).ToArray();
                var previous = CylinderTrimCasteljau(across, 0);
                for (var i = 1; i <= CylinderTrimCrossingSamples; i++)
                {
                    var station = (double)i / CylinderTrimCrossingSamples;
                    var value = CylinderTrimCasteljau(across, station);
                    var crossing = double.NaN;
                    if (previous != 0)
                    {
                        if (value == 0)
                        {
                            if (i < CylinderTrimCrossingSamples)
                                crossing = station;
                        }
                        else if ((value < 0) != (previous < 0))
                        {
                            var lo = (double)(i - 1) / CylinderTrimCrossingSamples;
                            var hi = station;
                            var fLo = previous;
                            for (var cut = 0; cut < CylinderTrimBisections; cut++)
                            {
                                var mid = 0.5 * (lo + hi);
                                if (mid <= lo || mid >= hi)
                                    break;
                                var fMid = CylinderTrimCasteljau(across, mid);
                                if (fMid == 0)
                                {
                                    lo = hi = mid;
                                    break;
                                }
                                if ((fMid < 0) == (fLo < 0))
                                    (lo, fLo) = (mid, fMid);
                                else
                                    hi = mid;
                            }
                            crossing = 0.5 * (lo + hi);
                        }
                    }
                    previous = value;
                    if (crossing > CylinderTrimCrossingEnd && crossing < 1 - CylinderTrimCrossingEnd &&
                        CylinderTrimCasteljau(along, crossing) > 0)
                        crossings.Add(start + crossing * (end - start));
                }
            }
            return crossings;
        }

        internal bool TryMap(HomogeneousPoint3d[] bezier, out int segment,
            [NotNullWhen(true)] out HomogeneousPoint2d[]? controls)
        {
            controls = null;
            segment = 0;
            var local = bezier.Select(Local).ToArray();
            var weights = local.Select(point => point.Weight).ToArray();
            var midpointWeight = CylinderTrimCasteljau(weights, 0.5);
            var x = CylinderTrimCasteljau(local.Select(point => point.X).ToArray(), 0.5) / midpointWeight;
            var y = CylinderTrimCasteljau(local.Select(point => point.Y).ToArray(), 0.5) / midpointWeight;
            var peak = _arcs[0].B1.At(x, y);
            for (var i = 1; i < _arcs.Count; i++)
            {
                var score = _arcs[i].B1.At(x, y);
                if (score >= peak)
                    (segment, peak) = (i, score);
            }
            if (peak < -1e-9)
                return false;

            var arc = _arcs[segment];
            var denominator = new double[local.Length];
            var circle = new double[local.Length];
            var linear = new double[local.Length];
            for (var i = 0; i < local.Length; i++)
            {
                var point = local[i];
                var b0 = arc.B0.At(point.X, point.Y, point.Weight);
                var b1 = arc.B1.At(point.X, point.Y, point.Weight);
                var b2 = arc.B2.At(point.X, point.Y, point.Weight);
                var numerator = arc.Weights.First * b1 + 2 * arc.Weights.Middle * b2;
                var d = numerator + 2 * arc.Weights.Middle * b0 + arc.Weights.Last * b1;
                denominator[i] = d;
                circle[i] = arc.Start * d + (arc.End - arc.Start) * numerator;
                linear[i] = _linearStart * point.Weight + (point.Height - _heightStart * point.Weight) * _linearScale;
            }

            var resultWeights = MultiplyCylinderTrimBernstein(denominator, weights);
            var resultCircle = MultiplyCylinderTrimBernstein(circle, weights);
            var resultLinear = MultiplyCylinderTrimBernstein(linear, denominator);
            var result = new HomogeneousPoint2d[resultWeights.Length];
            for (var i = 0; i < result.Length; i++)
            {
                var weight = resultWeights[i];
                if (!(weight > 0 && double.IsFinite(weight)))
                    return false;
                result[i] = new(swap ? new(resultLinear[i], resultCircle[i]) : new(resultCircle[i], resultLinear[i]), weight);
            }
            controls = result;
            return true;
        }
    }

    private readonly record struct CylinderTrimBarycentric(double X, double Y, double Constant)
    {
        internal double At(double x, double y) => X * x + Y * y + Constant;

        internal double At(double x, double y, double weight) => X * x + Y * y + Constant * weight;
    }

    private readonly record struct CylinderTrimArc(double Start, double End,
        (double First, double Middle, double Last) Weights,
        CylinderTrimBarycentric B0, CylinderTrimBarycentric B1, CylinderTrimBarycentric B2)
    {
        internal static bool TryCreate(double start, double end, Point2d first, Point2d middle, Point2d last,
            (double First, double Middle, double Last) weights, out CylinderTrimArc arc)
        {
            var area = (middle.X - first.X) * (last.Y - first.Y) - (middle.Y - first.Y) * (last.X - first.X);
            var scale = Math.Abs(first.X) + Math.Abs(first.Y) + 1;
            if (Math.Abs(area) <= (Math.BitIncrement(1d) - 1) * (scale * scale))
            {
                arc = default;
                return false;
            }
            arc = new(start, end, weights, Map(middle, last), Map(last, first), Map(first, middle));
            return true;

            CylinderTrimBarycentric Map(Point2d b, Point2d c) =>
                new((b.Y - c.Y) / area, (c.X - b.X) / area, (b.X * c.Y - b.Y * c.X) / area);
        }
    }
}
