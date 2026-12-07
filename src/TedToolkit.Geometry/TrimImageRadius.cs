// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the composed homogeneous radius enclosure in nurbs/b_spline_curve/trim_image.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static partial class TrimImageRadius
{
    private const int MaximumPieces = 4096;
    private const int MaximumHalvings = 64;
    private const int MaximumPatches = 4;
    private const double KnotSlack = 64d / (1L << 52);

    internal static bool Clears(BSplineCurve trim, BSplineSurface surface, ParameterInterval domain, double tolerance,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (domain.IsInitial || domain.Min < trim.DomainStart || domain.Max > trim.DomainEnd ||
            !(tolerance >= 0 && double.IsFinite(tolerance)) ||
            trim.Weights.ContainsAnyExcept(1d) || HasCornerKnot(trim, domain))
            return false;

        var pieces = new Queue<(double Min, double Max, int Depth)>();
        var start = domain.Min;
        foreach (var knot in trim.Knots)
        {
            if (knot <= start || knot >= domain.Max)
                continue;
            pieces.Enqueue((start, knot, 0));
            start = knot;
        }
        pieces.Enqueue((start, domain.Max, 0));
        for (var examined = 0; pieces.TryDequeue(out var piece); examined++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (examined >= MaximumPieces)
                return false;
            var (middle, span, parameter) = ReadPieceParameter(trim, piece.Min, piece.Max);
            var (u, v) = ComposeTrim(trim, span, parameter);
            var (rangeU, rangeV) = ReadTrimRange(trim, span, u, v);
            if (PieceClears(u, v, rangeU, rangeV, surface, tolerance))
                continue;
            if (piece.Depth >= MaximumHalvings || middle <= piece.Min || middle >= piece.Max)
                return false;
            pieces.Enqueue((piece.Min, middle, piece.Depth + 1));
            pieces.Enqueue((middle, piece.Max, piece.Depth + 1));
        }
        return true;
    }

    private static (double Middle, int Span, Interval[] Parameter) ReadPieceParameter(BSplineCurve trim, double min, double max)
    {
        var middle = double.Lerp(min, max, .5);
        var radius = Math.BitIncrement(Math.Max(middle - min, max - middle));
        var side = middle == min && min < max ? SplineKnotSide.Right : SplineKnotSide.Left;
        var span = SplineBasis.FindSpan(trim.Knots, trim.Degree, middle, side);
        return (middle, span, [middle, radius]);
    }

    private static (Interval U, Interval V) ReadTrimRange(BSplineCurve trim, int span, Interval[] u, Interval[] v)
    {
        var controls = trim.ControlPoints.Slice(span - trim.Degree, trim.Degree + 1);
        var minU = double.PositiveInfinity;
        var minV = double.PositiveInfinity;
        var maxU = double.NegativeInfinity;
        var maxV = double.NegativeInfinity;
        foreach (var point in controls)
        {
            minU = Math.Min(minU, point.X);
            minV = Math.Min(minV, point.Y);
            maxU = Math.Max(maxU, point.X);
            maxV = Math.Max(maxV, point.Y);
        }
        return (Intersect(Range(u), new(minU, maxU)), Intersect(Range(v), new(minV, maxV)));

        static Interval Intersect(Interval a, Interval b) => new(Math.Max(a.Low, b.Low), Math.Min(a.High, b.High));
    }

    private static bool PieceClears(Interval[] u, Interval[] v, Interval ur, Interval vr, BSplineSurface surface, double tolerance)
    {
        Span<int> spansU = stackalloc int[MaximumPatches];
        Span<int> spansV = stackalloc int[MaximumPatches];
        var countU = FindSpans(surface.KnotsU, surface.DegreeU, ur, spansU);
        var countV = FindSpans(surface.KnotsV, surface.DegreeV, vr, spansV);
        if (countU == 0 || countV == 0 || countU * countV > MaximumPatches)
            return false;
        foreach (var spanU in spansU[..countU])
            foreach (var spanV in spansV[..countV])
                if (!PatchClears(surface, spanU, spanV, u, v, tolerance))
                    return false;
        return true;
    }

    private static int FindSpans(ReadOnlySpan<double> knots, int degree, Interval range, Span<int> spans)
    {
        var first = knots[degree];
        var last = knots[knots.Length - degree - 1];
        var slack = KnotSlack * Math.Max(1, Math.Max(Math.Abs(first), Math.Abs(last)));
        if (!range.IsFinite || range.Low < first - slack || range.High > last + slack)
            return 0;
        var min = Math.Clamp(range.Low, first, last);
        var max = Math.Clamp(range.High, first, last);
        var begin = SplineBasis.FindSpan(knots, degree, min, SplineKnotSide.Left);
        var end = SplineBasis.FindSpan(knots, degree, max, SplineKnotSide.Right);
        var count = 0;
        for (var i = begin; i <= end; i++)
        {
            if (knots[i] == knots[i + 1])
                continue;
            if (count == spans.Length)
                return 0;
            spans[count++] = i;
        }
        return count;
    }

    private static (Interval[] U, Interval[] V) ComposeTrim(BSplineCurve trim, int span, Interval[] parameter)
    {
        var controls = trim.ControlPoints.Slice(span - trim.Degree, trim.Degree + 1);
        var u = new Interval[controls.Length][];
        var v = new Interval[controls.Length][];
        for (var i = 0; i < controls.Length; i++)
        {
            u[i] = [controls[i].X];
            v[i] = [controls[i].Y];
        }
        return (Compose(u, trim.Knots, span, parameter), Compose(v, trim.Knots, span, parameter));
    }

    private static bool HasCornerKnot(BSplineCurve trim, ParameterInterval domain)
    {
        var knots = trim.Knots;
        for (var start = trim.Degree + 1; start < trim.ControlPoints.Length;)
        {
            var knot = knots[start];
            var end = start + 1;
            while (end < knots.Length && knots[end] == knot)
                end++;
            var count = end - start;
            if (knot > trim.DomainStart && knot < trim.DomainEnd && domain.Contains(knot))
            {
                if (count > trim.Degree)
                    return true;
                if (count == trim.Degree)
                {
                    var (leftU, leftV) = ComposeTrim(trim, start - 1, [knot, 1]);
                    var (rightU, rightV) = ComposeTrim(trim, end - 1, [knot, 1]);
                    var a = new RoundedVector3d(LinearCoefficient(leftU), LinearCoefficient(leftV), default);
                    var b = new RoundedVector3d(LinearCoefficient(rightU), LinearCoefficient(rightV), default);
                    var la = a.Length();
                    var lb = b.Length();
                    var roundoff = (KnotSlack * la * lb + 2 * (HalfWidth(a) * lb + la * HalfWidth(b))).High;
                    if (!(a.Dot(b).Low > 0 && a.Cross(b).Z.Magnitude <= roundoff))
                        return true;
                }
            }
            start = end;
        }
        return false;

        static Interval LinearCoefficient(Interval[] coefficients) => coefficients.Length > 1 ? coefficients[1] : default;
        static Interval HalfWidth(RoundedVector3d tangent) => new RoundedVector3d(
            Width(tangent.X), Width(tangent.Y), default).Length();
        static Interval Width(Interval range) => ((Interval)range.High).TightSubtract(range.Low).TightMultiply(.5);
    }

    private static bool PatchClears(BSplineSurface surface, int spanU, int spanV, Interval[] u, Interval[] v,
        double tolerance)
    {
        var x = ComposeSurface(surface, spanU, spanV, u, v, 0);
        var y = ComposeSurface(surface, spanU, spanV, u, v, 1);
        var z = ComposeSurface(surface, spanU, spanV, u, v, 2);
        Interval[] weight = surface.Weights.IsEmpty ? [1] : ComposeSurface(surface, spanU, spanV, u, v, 3);
        var weightRange = Range(weight);
        if (!weightRange.IsFinite || weightRange.Low <= 0)
            return false;
        var weightSlope = Derivative(weight);
        Interval[] Numerator(Interval[] axis) => Subtract(Multiply(Derivative(axis), weight), Multiply(axis, weightSlope));

        // For the image Q/W, speed uses N = Q'W - QW'. In the cross product the W' terms cancel.
        var nx = Numerator(x);
        var ny = Numerator(y);
        var nz = Numerator(z);
        var dx = Derivative(nx);
        var dy = Derivative(ny);
        var dz = Derivative(nz);
        var turn = new RoundedVector3d(
            Range(Subtract(Multiply(ny, dz), Multiply(nz, dy))),
            Range(Subtract(Multiply(nz, dx), Multiply(nx, dz))),
            Range(Subtract(Multiply(nx, dy), Multiply(ny, dx)))).Length();
        Vector3d midpointTangent = new(Midpoint(nx[0]), Midpoint(ny[0]), Midpoint(nz[0]));
        if (!midpointTangent.TryNormalizeDirection(out var direction))
            return false;
        var along = Range(Add(Add(Scale(nx, direction.X), Scale(ny, direction.Y)), Scale(nz, direction.Z)));
        var directionLength = new RoundedVector3d(direction).Length();
        var speed = ((Interval)along.Low).TightDivide(directionLength * ((Interval)weightRange.High).Square());
        if (!speed.IsFinite || speed.Low <= 0 || !turn.IsFinite)
            return false;
        var speedLower = (Interval)speed.Low;
        var lhs = speedLower.Square().TightMultiply(speedLower);
        var rhs = ((Interval)tolerance).TightMultiply(turn.High)
            .TightDivide(((Interval)weightRange.Low).Square().Square());
        return lhs.IsFinite && rhs.IsFinite && lhs.Low >= rhs.High;

        static double Midpoint(Interval range) => double.Lerp(range.Low, range.High, .5);
    }

    private static Interval[] ComposeSurface(BSplineSurface surface, int spanU, int spanV, Interval[] u, Interval[] v, int axis)
    {
        var firstU = spanU - surface.DegreeU;
        var firstV = spanV - surface.DegreeV;
        var stride = surface.KnotsV.Length - surface.DegreeV - 1;
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        var origin = Coordinate(points[firstU * stride + firstV], axis);
        var net = new Interval[surface.DegreeU + 1][];
        var row = new Interval[surface.DegreeV + 1][];
        for (var i = 0; i < net.Length; i++)
        {
            for (var j = 0; j < row.Length; j++)
            {
                var index = (firstU + i) * stride + firstV + j;
                Interval weight = weights.IsEmpty ? 1 : weights[index];
                row[j] = axis == 3 ? [weight] :
                    [((Interval)Coordinate(points[index], axis)).TightSubtract(origin).TightMultiply(weight)];
            }
            net[i] = Compose(row, surface.KnotsV, spanV, v);
        }
        return Compose(net, surface.KnotsU, spanU, u);

        static double Coordinate(Point3d point, int axis) => axis switch { 0 => point.X, 1 => point.Y, 2 => point.Z, _ => 0 };
    }

    // De Boor on a fixed knot span, with a polynomial in [-1,1] as the argument.
    private static Interval[] Compose(Interval[][] controls, ReadOnlySpan<double> knots, int span, Interval[] parameter)
    {
        var degree = controls.Length - 1;
        for (var level = 1; level <= degree; level++)
            for (var i = degree; i >= level; i--)
            {
                Interval low = knots[span - degree + i];
                Interval high = knots[span + i + 1 - level];
                var fraction = Subtract(parameter, [low]);
                var width = high.TightSubtract(low);
                for (var j = 0; j < fraction.Length; j++)
                    fraction[j] = fraction[j].TightDivide(width);
                controls[i] = Add(controls[i - 1], Multiply(Subtract(controls[i], controls[i - 1]), fraction));
            }
        return controls[^1];
    }

    private static Interval[] Derivative(Interval[] coefficients)
    {
        var result = new Interval[Math.Max(1, coefficients.Length - 1)];
        for (var i = 1; i < coefficients.Length; i++)
            result[i - 1] = coefficients[i].TightMultiply(i);
        return WithoutTrailingZeros(result);
    }

    private static Interval[] Multiply(Interval[] a, Interval[] b)
    {
        var result = new Interval[a.Length + b.Length - 1];
        for (var i = 0; i < a.Length; i++)
            for (var j = 0; j < b.Length; j++)
                result[i + j] = result[i + j].TightAdd(a[i].TightMultiply(b[j]));
        return WithoutTrailingZeros(result);
    }

    private static Interval[] Add(Interval[] a, Interval[] b) => Combine(a, b, subtract: false);
    private static Interval[] Subtract(Interval[] a, Interval[] b) => Combine(a, b, subtract: true);

    private static Interval[] Combine(Interval[] a, Interval[] b, bool subtract)
    {
        var result = new Interval[Math.Max(a.Length, b.Length)];
        a.CopyTo(result, 0);
        for (var i = 0; i < b.Length; i++)
            result[i] = subtract ? result[i].TightSubtract(b[i]) : result[i].TightAdd(b[i]);
        return WithoutTrailingZeros(result);
    }

    private static Interval[] Scale(Interval[] a, double scale)
    {
        var result = new Interval[a.Length];
        for (var i = 0; i < a.Length; i++)
            result[i] = a[i].TightMultiply(scale);
        return WithoutTrailingZeros(result);
    }

    private static Interval[] WithoutTrailingZeros(Interval[] coefficients)
    {
        var length = coefficients.Length;
        while (length > 1 && coefficients[length - 1] == default)
            length--;
        return length == coefficients.Length ? coefficients : coefficients[..length];
    }

    private static Interval Range(Interval[] polynomial)
    {
        var radius = RadiusOfRange(polynomial);
        return polynomial[0].TightAdd(new(-radius, radius));
    }

    private static double RadiusOfRange(Interval[] polynomial)
    {
        Interval width = 0;
        for (var i = 1; i < polynomial.Length; i++)
            width = width.TightAdd(polynomial[i].Magnitude);
        return width.High;
    }
}
