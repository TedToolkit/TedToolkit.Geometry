// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/geom/parameter_line.rs.

using System.Numerics;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Extracts the exact lift of the UV segment as a rational B-spline parameterized from zero to one.</summary>
    /// <param name="start">The first finite UV point in the active surface domain.</param>
    /// <param name="end">The distinct last finite UV point in the active surface domain.</param>
    /// <exception cref="ArgumentException">An endpoint or an extracted control is invalid.</exception>
    /// <exception cref="NotSupportedException">The lifted segment crosses a discontinuity or exceeds the supported degree.</exception>
    /// <exception cref="InvalidOperationException">The extraction exceeds its space or work limit.</exception>
    public HomogeneousBSplineCurve ExtractParameterLine(Point2d start, Point2d end)
    {
        var remaining = int.MaxValue;
        return ExtractParameterLine(start, end, ref remaining);
    }

    /// <inheritdoc cref="ExtractParameterLine(Point2d, Point2d)"/>
    /// <param name="start">The first finite UV point in the active surface domain.</param>
    /// <param name="end">The distinct last finite UV point in the active surface domain.</param>
    /// <param name="remainingWork">Shared work budget. Completed charges are retained if extraction fails.</param>
    public HomogeneousBSplineCurve ExtractParameterLine(Point2d start, Point2d end, ref int remainingWork) =>
        SplineParameterLine.Extract(new(this), start, end, ref remainingWork);
}

public sealed partial class HomogeneousBSplineSurface
{
    /// <inheritdoc cref="BSplineSurface.ExtractParameterLine(Point2d, Point2d)"/>
    /// <remarks>The lifted controls must have finite, strictly positive weights.</remarks>
    public HomogeneousBSplineCurve ExtractParameterLine(Point2d start, Point2d end)
    {
        var remaining = int.MaxValue;
        return ExtractParameterLine(start, end, ref remaining);
    }

    /// <inheritdoc cref="BSplineSurface.ExtractParameterLine(Point2d, Point2d, ref int)"/>
    public HomogeneousBSplineCurve ExtractParameterLine(Point2d start, Point2d end, ref int remainingWork) =>
        SplineParameterLine.Extract(new(this), start, end, ref remainingWork);
}

/// <summary>Bernstein restriction of local spline bases and homogeneous spline rows.</summary>
public static class SplineParameterLine
{
    private const int MaximumDegree = 16;
    private const int MaximumKnots = 1 << 14;
    private const int MaximumSurfacePoints = 1 << 20;
    private const double MinimumNormal = 2.2250738585072014e-308;

    /// <summary>Gets the two coefficients for inserting a knot into one local B-spline basis.</summary>
    /// <returns>The left and right coefficients, or null if the knot is outside the basis support or the knots are malformed.</returns>
    public static (double Left, double Right)? SplitBasis(ReadOnlySpan<double> knots, double knot) =>
        AreKnotsOrdered(knots) ? ReadSplit(knots, knot) : null;

    /// <summary>Gets a local B-spline basis's Bernstein coefficients over an increasing interval with no interior knots.</summary>
    /// <exception cref="ArgumentException">The knots or the interval are invalid.</exception>
    /// <exception cref="NotSupportedException">The degree exceeds sixteen.</exception>
    /// <exception cref="InvalidOperationException">The knot or extraction work limit is exceeded.</exception>
    public static double[] GetBezierBasis(ReadOnlySpan<double> knots, double start, double end)
    {
        if (knots.Length > MaximumKnots)
            throw new InvalidOperationException("The knot limit was exceeded.");
        if (!AreKnotsOrdered(knots) || !(start < end && double.IsFinite(start) && double.IsFinite(end)))
            throw new ArgumentException("The knots and increasing interval must be finite.");
        if (knots.Length - 2 > MaximumDegree)
            throw new NotSupportedException("The basis degree must not exceed sixteen.");
        foreach (var knot in knots)
            if (knot > start && knot < end)
                throw new ArgumentException("The Bernstein interval contains an interior knot.");
        return ReadBezierBasis(knots, start, end);
    }

    /// <summary>Clamps a homogeneous control row to the interval, keeping the original parameters.</summary>
    /// <exception cref="ArgumentNullException">The row is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval is invalid or outside the active domain.</exception>
    /// <exception cref="InvalidOperationException">The knot limit is exceeded.</exception>
    public static HomogeneousBSplineCurve RestrictRow(HomogeneousBSplineCurve row, ParameterInterval interval)
    {
        ArgumentNullException.ThrowIfNull(row);
        if (row.Knots.Length > MaximumKnots)
            throw new InvalidOperationException("The knot limit was exceeded.");
        return row.Extract(interval);
    }

    internal static HomogeneousBSplineCurve Extract(CertifiedSplinePartials.Net net, Point2d start, Point2d end, ref int remaining)
    {
        if (net.DegreeU is < 1 or > MaximumDegree || net.DegreeV is < 1 or > MaximumDegree ||
            (long)net.CountU * net.CountV > MaximumSurfacePoints)
            throw new ArgumentException("The surface dimensions exceed the parameter-line evaluator.");
        if (start == end || !start.IsFinite || !end.IsFinite ||
            !InDomain(net.KnotsU, net.DegreeU, start.X, end.X) || !InDomain(net.KnotsV, net.DegreeV, start.Y, end.Y))
            throw new ArgumentException("The UV segment needs distinct finite points inside the surface domain.");

        var degreeU = start.X == end.X ? 0 : net.DegreeU;
        var degreeV = start.Y == end.Y ? 0 : net.DegreeV;
        var degree = degreeU + degreeV;
        if (degree > MaximumDegree)
            throw new NotSupportedException("The extracted curve's degree exceeds sixteen.");
        Charge(ref remaining, net.KnotsU.Length + net.KnotsV.Length);
        if (net.KnotsU.Length > MaximumKnots || net.KnotsV.Length > MaximumKnots)
            throw new InvalidOperationException("The knot limit was exceeded.");

        var crossings = new List<KnotCrossing>();
        AppendCrossings(net, start.X, end.X, alongU: true, crossings, ref remaining);
        AppendCrossings(net, start.Y, end.Y, alongU: false, crossings, ref remaining);
        var cutCount = crossings.Count + 2;
        Charge(ref remaining, cutCount * 2 * (1 + BitOperations.Log2((uint)cutCount)));
        var cuts = ReadCuts(crossings, start, end);
        var work = cuts.Count * (net.DegreeU + 1) * (net.DegreeV + 1) * (degreeU + 1) * (degreeV + 1);
        if (cuts.Count > 257 || work > 2_000_000)
            throw new InvalidOperationException("The parameter-line extraction limit was exceeded.");
        Charge(ref remaining, work);

        var origin = Project(LiftSpan(net, start, start, 0, 0, default)[0]).OffsetFrom(default);
        var points = new List<HomogeneousPoint3d>(degree * (cuts.Count - 1) + 1);
        var knots = new List<double>(points.Capacity + degree + 1);
        Repeat(knots, 0, degree + 1);
        var previousScale = 0d;
        for (var i = 0; i < cuts.Count - 1; i++)
        {
            var (from, to) = (cuts[i].Uv, cuts[i + 1].Uv);
            var controls = LiftSpan(net, from, to, degreeU, degreeV, origin);
            var first = Project(controls[0]);
            var scale = 0d;
            foreach (var control in controls)
                if (Math.Abs(control.Weight) > MinimumNormal && control.TryGetCartesianPoint(out var point))
                    scale = Math.Max(scale, point.OffsetFrom(first).Length);
            if (points.Count > 0)
            {
                if (Project(points[^1]).OffsetFrom(first).Length > 1e-9 * Math.Max(previousScale, scale))
                    throw new NotSupportedException("The parameter line crosses a discontinuous surface.");
                var factor = points[^1].Weight / controls[0].Weight;
                for (var index = 0; index < controls.Length; index++)
                    controls[index] = new(controls[index].Numerator.Scale(factor), controls[index].Weight * factor);
            }
            previousScale = scale;
            for (var index = 0; index < controls.Length; index++)
            {
                var control = controls[index];
                if (!(control.Weight > 0 && double.IsFinite(control.Weight)) || !control.Numerator.IsFinite)
                    throw new ArgumentException("Extracted controls must have finite coordinates and positive finite weights.");
                if (i == 0 || index != 0)
                    points.Add(control);
            }
            Repeat(knots, cuts[i + 1].Fraction, i + 2 == cuts.Count ? degree + 1 : degree);
        }
        for (var i = 0; i < points.Count; i++)
        {
            var control = points[i];
            points[i] = new(control.Numerator.Add(origin.Scale(control.Weight)), control.Weight);
        }
        return new(degree, points.ToArray(), knots.ToArray());
    }

    private static void AppendCrossings(CertifiedSplinePartials.Net net, double start, double end, bool alongU,
        List<KnotCrossing> output, ref int remaining)
    {
        if (start == end)
            return;
        var knots = alongU ? net.KnotsU : net.KnotsV;
        var degree = alongU ? net.DegreeU : net.DegreeV;
        var low = Math.Min(start, end);
        var high = Math.Max(start, end);
        for (var first = 0; first < knots.Length;)
        {
            var knot = knots[first];
            var next = first + 1;
            while (next < knots.Length && knots[next] == knot)
                next++;
            if (knot > low && knot < high)
            {
                if (next - first > degree)
                {
                    var count = alongU ? net.CountV : net.CountU;
                    Charge(ref remaining, count);
                    var boundary = next - degree - 1;
                    for (var i = 0; i < count; i++)
                    {
                        var previous = alongU ? Read(net, boundary - 1, i) : Read(net, i, boundary - 1);
                        var following = alongU ? Read(net, boundary, i) : Read(net, i, boundary);
                        if (previous != following)
                            throw new NotSupportedException("The parameter line crosses a discontinuous surface.");
                    }
                }
                var fraction = (knot - start) / (end - start);
                if (!(fraction > 0 && fraction < 1))
                    throw new ArgumentException("An interior knot crossing rounded to an endpoint.");
                output.Add(new(fraction, alongU, knot));
            }
            first = next;
        }
    }

    private static List<Cut> ReadCuts(List<KnotCrossing> crossings, Point2d start, Point2d end)
    {
        crossings.Sort(static (a, b) => a.Fraction.CompareTo(b.Fraction));
        List<Cut> cuts = [new(0, start)];
        var delta = end.OffsetFrom(start);
        var hasU = false;
        var hasV = false;
        foreach (var crossing in crossings)
        {
            if (cuts[^1].Fraction != crossing.Fraction)
            {
                cuts.Add(new(crossing.Fraction, start.Along(delta, crossing.Fraction)));
                hasU = hasV = false;
            }
            var point = cuts[^1].Uv;
            if (crossing.AlongU)
            {
                if (hasU && point.X != crossing.Knot)
                    throw new ArgumentException("Distinct knot crossings rounded to the same fraction.");
                point = point with { X = crossing.Knot };
                hasU = true;
            }
            else
            {
                if (hasV && point.Y != crossing.Knot)
                    throw new ArgumentException("Distinct knot crossings rounded to the same fraction.");
                point = point with { Y = crossing.Knot };
                hasV = true;
            }
            cuts[^1] = new(crossing.Fraction, point);
        }
        cuts.Add(new(1, end));
        return cuts;
    }

    private static HomogeneousPoint3d[] LiftSpan(CertifiedSplinePartials.Net net, Point2d from, Point2d to,
        int degreeU, int degreeV, Vector3d origin)
    {
        var u = ReadCoefficients(net.KnotsU, net.DegreeU, degreeU, from.X, to.X, out var firstU);
        var v = ReadCoefficients(net.KnotsV, net.DegreeV, degreeV, from.Y, to.Y, out var firstV);
        var degree = degreeU + degreeV;
        var result = new HomogeneousPoint3d[degree + 1];
        for (var j = 0; j < v.Length; j++)
            for (var i = 0; i < u.Length; i++)
            {
                var control = Read(net, firstU + i, firstV + j);
                var numerator = control.Numerator.Subtract(origin.Scale(control.Weight));
                for (var b = 0; b <= degreeV; b++)
                    for (var a = 0; a <= degreeU; a++)
                    {
                        var ratio = (double)RoundedBernstein.Binomial(degreeU, a) * RoundedBernstein.Binomial(degreeV, b) /
                            RoundedBernstein.Binomial(degree, a + b);
                        var factor = u[i][a] * v[j][b] * ratio;
                        ref var slot = ref result[a + b];
                        slot = new(slot.Numerator.Add(numerator.Scale(factor)), slot.Weight + control.Weight * factor);
                    }
            }
        return result;
    }

    private static double[][] ReadCoefficients(ReadOnlySpan<double> knots, int degree, int polynomialDegree,
        double from, double to, out int first)
    {
        var low = Math.Min(from, to);
        var high = Math.Max(from, to);
        var span = SplineBasis.FindSpan(knots, degree, low);
        if (high > knots[span + 1])
            throw new ArgumentException("A knot crossing could not be resolved within the parameter line.");
        first = span - degree;
        var result = new double[degree + 1][];
        if (from == to)
        {
            Span<double> basis = stackalloc double[degree + 1];
            SplineBasis.EvaluateOnSpan(knots, from, basis, default, span);
            for (var i = 0; i < result.Length; i++)
            {
                result[i] = new double[polynomialDegree + 1];
                Array.Fill(result[i], basis[i]);
            }
            return result;
        }
        for (var i = 0; i < result.Length; i++)
        {
            var values = ReadBezierBasis(knots.Slice(first + i, degree + 2), low, high);
            if (to < from)
                Array.Reverse(values);
            result[i] = values;
        }
        return result;
    }

    private static double[] ReadBezierBasis(ReadOnlySpan<double> knots, double start, double end)
    {
        var result = new double[knots.Length - 1];
        var pending = new Stack<(double[] Knots, double Scale)>();
        pending.Push((knots.ToArray(), 1));
        var steps = 0;
        while (pending.TryPop(out var item))
        {
            if (++steps > 4096)
                throw new InvalidOperationException("Bernstein basis extraction did not converge within its work limit.");
            var local = item.Knots.AsSpan();
            if (local[^1] <= start || local[0] >= end || item.Scale == 0)
                continue;
            if (local[0] < start || local[^1] > end)
            {
                var knot = local[0] < start ? start : end;
                var (left, right) = ReadSplit(local, knot) ??
                    throw new ArgumentException("A knot insertion is outside the basis support.");
                var index = 0;
                while (index < local.Length && local[index] <= knot)
                    index++;
                var merged = new double[local.Length + 1];
                local[..index].CopyTo(merged);
                merged[index] = knot;
                local[index..].CopyTo(merged.AsSpan(index + 1));
                pending.Push((merged[..^1], item.Scale * left));
                pending.Push((merged[1..], item.Scale * right));
                continue;
            }
            var count = 0;
            for (var i = local.Length - 1; i >= 0 && local[i] == end; i--)
                count++;
            if (count > 0 && count <= result.Length)
                result[count - 1] += item.Scale;
        }
        return result;
    }

    private static (double Left, double Right)? ReadSplit(ReadOnlySpan<double> knots, double knot)
    {
        if (knots.Length < 2 || !(knot >= knots[0] && knot <= knots[^1]))
            return null;
        var left = knot >= knots[^2] ? 1 : (knot - knots[0]) / (knots[^2] - knots[0]);
        var right = knot <= knots[1] ? 1 : (knots[^1] - knot) / (knots[^1] - knots[1]);
        return (left, right);
    }

    private static bool AreKnotsOrdered(ReadOnlySpan<double> knots)
    {
        if (knots.Length < 2 || !double.IsFinite(knots[0]))
            return false;
        for (var i = 1; i < knots.Length; i++)
            if (!double.IsFinite(knots[i]) || knots[i] < knots[i - 1])
                return false;
        return true;
    }

    private static bool InDomain(ReadOnlySpan<double> knots, int degree, double a, double b) =>
        Math.Min(a, b) >= knots[degree] && Math.Max(a, b) <= knots[^(degree + 1)];

    private static HomogeneousPoint3d Read(CertifiedSplinePartials.Net net, int u, int v)
    {
        var control = net.Read(u, v, default);
        return new(control.Numerator.ToVector(), control.Weight.ToDouble());
    }

    private static Point3d Project(HomogeneousPoint3d point) =>
        Math.Abs(point.Weight) > MinimumNormal && point.TryGetCartesianPoint(out var value)
            ? value : throw new ArgumentException("The parameter-line endpoint has no finite projection.");

    private static void Charge(ref int remaining, int work)
    {
        if (remaining < work)
            throw new InvalidOperationException("The parameter-line extraction exceeded its shared work budget.");
        remaining -= work;
    }

    private static void Repeat(List<double> values, double item, int count)
    {
        for (var i = 0; i < count; i++)
            values.Add(item);
    }

    private readonly record struct KnotCrossing(double Fraction, bool AlongU, double Knot);

    private readonly record struct Cut(double Fraction, Point2d Uv);
}
