// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts touch_is_alone and the derivative-cone proof in curve/curve/p8.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    /// <summary>Certifies at most one geometric meeting between two bounded curve intervals.</summary>
    /// <param name="first">The first curve.</param>
    /// <param name="firstInterval">Its finite interval of positive width.</param>
    /// <param name="second">The second curve.</param>
    /// <param name="secondInterval">Its finite interval of positive width.</param>
    /// <returns>True when the bounds certify at most one meeting. False also covers inconclusive bounds.</returns>
    /// <remarks>Uses derivative cones and, when needed, subdivision of the control hulls.
    /// A conic may also certify a single contact region through its implicit equation.</remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    public static bool CanCertifyAtMostOneMeeting(this ICurve3d first, ParameterInterval firstInterval,
        ICurve3d second, ParameterInterval secondInterval)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (TryReadContactSpans(first, firstInterval, out var netsA, out var cutsA) &&
            TryReadContactSpans(second, secondInterval, out var netsB, out var cutsB) &&
            (DerivativeConesSeparate(netsA, netsB) ||
             SubdivisionSeparatesContacts(first, firstInterval, netsA, cutsA, second, secondInterval, netsB, cutsB)))
            return true;
        return ConicSeparatesContacts(first, firstInterval, second, secondInterval) ||
            ConicSeparatesContacts(second, secondInterval, first, firstInterval);
    }

    private static bool DerivativeConesSeparate(IReadOnlyList<RoundedSplineControl[]> netsA, IReadOnlyList<RoundedSplineControl[]> netsB)
    {
        var forward = new List<RoundedVector3d>();
        foreach (var net in netsA)
            AppendDerivativeCone(net, forward);
        var firstCount = forward.Count;
        foreach (var net in netsB)
            AppendDerivativeCone(net, forward);
        if (!InOpenHalfSpace(forward))
            return false;

        // A repeated chord could run backward on the second curve.
        for (var i = firstCount; i < forward.Count; i++)
            forward[i] *= -1;
        return InOpenHalfSpace(forward);
    }

    private static void AppendDerivativeCone(RoundedSplineControl[] controls, List<RoundedVector3d> generators)
    {
        if (Array.TrueForAll(controls, control => control.Weight == (Interval)1))
        {
            for (var i = 0; i + 1 < controls.Length; i++)
                generators.Add(TightDifference(controls[i + 1].Project(), controls[i].Project()));
            return;
        }

        var origin = controls[0].Project();
        var weights = new Interval[controls.Length];
        var positions = new RoundedVector3d[controls.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            weights[i] = control.Weight;
            positions[i] = TightDifference(new(control.X, control.Y, control.Z), origin * control.Weight);
        }
        var weightSlope = Differences(weights);
        var x = Numerator(Array.ConvertAll(positions, value => value.X));
        var y = Numerator(Array.ConvertAll(positions, value => value.Y));
        var z = Numerator(Array.ConvertAll(positions, value => value.Z));
        for (var i = 0; i < x.Length; i++)
            generators.Add(new(x[i], y[i], z[i]));

        // The derivative's denominator and common degree factor are positive.
        Interval[] Numerator(Interval[] coordinate)
        {
            var a = RoundedBernstein.Product(Differences(coordinate), weights);
            var b = RoundedBernstein.Product(coordinate, weightSlope);
            for (var i = 0; i < a.Length; i++)
                a[i] = a[i].TightSubtract(b[i]);
            return a;
        }

        static Interval[] Differences(Interval[] row)
        {
            var differences = new Interval[row.Length - 1];
            for (var i = 0; i < differences.Length; i++)
                differences[i] = row[i + 1].TightSubtract(row[i]);
            return differences;
        }
    }

    private static bool InOpenHalfSpace(List<RoundedVector3d> generators)
    {
        var units = new Vector3d[generators.Count];
        for (var i = 0; i < generators.Count; i++)
        {
            var direction = generators[i];
            var center = new Vector3d(Middle(direction.X), Middle(direction.Y), Middle(direction.Z));
            if (!center.TryNormalizeDirection(out units[i]))
                return false;
        }

        for (var i = 0; i < units.Length; i++)
        for (var j = i; j < units.Length; j++)
            if (Separates(units[i].Add(units[j])))
                return true;
        for (var i = 0; i < units.Length; i++)
        for (var j = i + 1; j < units.Length; j++)
        for (var k = j + 1; k < units.Length; k++)
        {
            var normal = units[i].Subtract(units[j]).Cross(units[i].Subtract(units[k]));
            if (Separates(normal) || Separates(normal.Scale(-1)))
                return true;
        }
        return false;

        bool Separates(Vector3d normal)
        {
            var axis = new RoundedVector3d(normal);
            return generators.TrueForAll(direction => direction.Dot(axis).Low > 0);
        }

        static double Middle(Interval value) => double.Lerp(value.Low, value.High, .5);
    }

    /// <summary>Certifies that a contact with a straight span is isolated at the supplied tolerance.</summary>
    /// <param name="first">The first curve.</param>
    /// <param name="firstInterval">The interval on the first curve, inside its domain.</param>
    /// <param name="second">The second curve.</param>
    /// <param name="secondInterval">The interval on the second curve, inside its domain.</param>
    /// <param name="contact">Paired contact parameters on the first and second curve.</param>
    /// <param name="tolerance">The finite nonnegative spatial tolerance for the contact region.</param>
    /// <returns>True when a straight span meets a continuous-tangent spline or Hermite curve in a certified isolated region.</returns>
    /// <remarks>An inconclusive bound returns false. Both operand orders are considered.</remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    public static bool CanCertifyIsolatedTouch(this ICurve3d first, ParameterInterval firstInterval,
        ICurve3d second, ParameterInterval secondInterval, (double First, double Second) contact, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)) ||
            !firstInterval.Contains(contact.First) || !secondInterval.Contains(contact.Second))
            return false;
        return IsIsolatedAgainstLine(first, firstInterval, contact.First, second, secondInterval, contact.Second, tolerance) ||
            IsIsolatedAgainstLine(second, secondInterval, contact.Second, first, firstInterval, contact.First, tolerance);
    }

    private static bool IsIsolatedAgainstLine(ICurve3d line, ParameterInterval lineInterval, double onLine,
        ICurve3d curved, ParameterInterval curvedInterval, double onCurve, double tolerance)
    {
        if (!TryReadContactSpans(line, lineInterval, out var lineNets, out _) ||
            lineNets.Count != 1 || lineNets[0].Length != 2 ||
            !TryReadContactSpans(curved, curvedInterval, out var nets, out var cuts) || nets[0].Length < 3)
            return false;
        var bounds = ReadPathBounds(curved, curvedInterval);
        if (!double.IsFinite(bounds.Speed) || bounds.Acceleration is null)
            return false;

        var origin = lineNets[0][0].Project();
        var end = lineNets[0][1].Project();
        var chord = TightDifference(end, origin);
        var chordScale = MaximumMagnitude(chord);
        if (!(chordScale > 0 && double.IsFinite(chordScale)) || !(chord.ScaledLength().Low > 0))
            return false;
        var direction = new RoundedVector3d(chord.X.TightDivide(chordScale), chord.Y.TightDivide(chordScale), chord.Z.TightDivide(chordScale));

        // The double cross product defines an exactly perpendicular covector for
        // the line inside the enclosure. The curve jet only chooses its orientation.
        RoundedVector3d normal;
        try
        {
            normal = direction.Cross(new(curved.EvaluateJet(onCurve, SplineKnotSide.Right).SecondDerivative)).Cross(direction);
        }
        catch (ArithmeticException)
        {
            return false;
        }
        var normalLength = normal.ScaledLength();
        if (!(normalLength.Low > 0 && normalLength.IsFinite))
            return false;

        var size = Math.Max(MaximumMagnitude(origin), MaximumMagnitude(end));
        var reach = 0d;
        if (curved is BSplineCurve spline)
        {
            // Clipping a Bernstein net can leave a small hull. Roundoff in its
            // coefficients still scales with the original controls supporting it.
            foreach (var point in ReadContactSupport(spline, curvedInterval))
            {
                var control = new RoundedVector3d(point);
                size = Math.Max(size, MaximumMagnitude(control));
                reach = Math.Max(reach, UpperNorm(TightDifference(control, origin)));
            }
        }
        var largestWeight = 0d;
        var curvature = double.PositiveInfinity;
        var value = default(Interval);
        var slope = default(Interval);
        var sampled = false;
        for (var span = 0; span < nets.Count; span++)
        {
            var controls = nets[span];
            var g = new Interval[controls.Length];
            var firstDerivative = new Interval[controls.Length - 1];
            for (var i = 0; i < controls.Length; i++)
            {
                var control = controls[i];
                var point = control.Project();
                size = Math.Max(size, MaximumMagnitude(point));
                reach = Math.Max(reach, UpperNorm(TightDifference(point, origin)));
                largestWeight = Math.Max(largestWeight, control.Weight.High);
                g[i] = normal.Dot(TightDifference(new(control.X, control.Y, control.Z), origin * control.Weight));
            }

            var width = ((Interval)cuts[span + 1]).TightSubtract(cuts[span]);
            var degree = controls.Length - 1;
            var firstFactor = ((Interval)degree).TightDivide(width);
            var secondFactor = ((Interval)(degree - 1)).TightDivide(width);
            for (var i = 0; i < firstDerivative.Length; i++)
                firstDerivative[i] = g[i + 1].TightSubtract(g[i]).TightMultiply(firstFactor);
            for (var i = 0; i < firstDerivative.Length - 1; i++)
            {
                var lower = firstDerivative[i + 1].TightSubtract(firstDerivative[i]).TightMultiply(secondFactor).Low;
                curvature = Math.Min(curvature, lower);
            }

            if (!sampled && cuts[span] <= onCurve && onCurve <= cuts[span + 1])
            {
                var fraction = onCurve == cuts[span] ? default : onCurve == cuts[span + 1] ? (Interval)1 :
                    ((Interval)onCurve).TightSubtract(cuts[span]).TightDivide(width);
                value = EvaluateContactBernstein(g, fraction);
                slope = EvaluateContactBernstein(firstDerivative, fraction);
                sampled = true;
            }
        }

        if (!sampled || !value.IsFinite || !slope.IsFinite || !(curvature > 0 && double.IsFinite(curvature)) ||
            !CertifiedCurveSegments.TryGetPoint(line, onLine, SplineKnotSide.Right, out var a) ||
            !CertifiedCurveSegments.TryGetPoint(curved, onCurve, SplineKnotSide.Right, out var b))
            return false;
        var zero = ((Interval)Line3d.EffectiveZero * (1 + (Interval)size)).High;
        if (!(UpperNorm(TightDifference(a, b)) <= zero))
            return false;

        // g lies above a parabola with curvature kappa. Its minimum and the
        // height corresponding to the meeting zero bound the entire contact run.
        var least = (value - ((Interval)slope.Magnitude).Square().TightDivide((Interval)2 * curvature)).Low;
        var envelope = (Interval)normalLength.High * largestWeight;
        var roundingRoom = (envelope * reach * CertifiedGeometry.Gamma(16)).High;
        var contactHeight = envelope * zero * 2 + roundingRoom;
        if (!double.IsFinite(least) || !contactHeight.IsFinite ||
            !RunFits(contactHeight.High, tolerance))
            return false;
        return least >= -roundingRoom || RunFits(roundingRoom, zero);

        bool RunFits(double height, double limit)
        {
            var square = (((Interval)height - least) * 2).TightDivide(curvature);
            if (!square.IsFinite || square.High < 0)
                return false;
            var halfWidth = Math.BitIncrement(Math.Sqrt(square.High));
            return ((Interval)2 * halfWidth * bounds.Speed).High <= limit;
        }
    }

    private static Interval EvaluateContactBernstein(Span<Interval> coefficients, Interval fraction)
    {
        for (var count = coefficients.Length - 1; count > 0; count--)
            for (var i = 0; i < count; i++)
                coefficients[i] = Interval.InterpolateConvex(coefficients[i], coefficients[i + 1], fraction);
        return coefficients[0];
    }

    private static bool TryReadContactSpans(ICurve3d curve, ParameterInterval range, out List<RoundedSplineControl[]> nets,
        out List<double> cuts)
    {
        nets = [];
        cuts = [range.Min];
        if (!(curve.DomainStart <= range.Min && range.Length > 0 && double.IsFinite(range.Length) && range.Max <= curve.DomainEnd))
            return false;
        var source = curve is ProjectedCurve3d projected && projected.Projection.TryGetParallelDirections(out _, out _, out _)
            ? projected.SourceCurve
            : curve;
        if (source is BSplineCurve spline)
        {
            if (!spline.TryGetDerivativeBounds(range, out _, out _) || !spline.Weights.IsEmpty && spline.Degree > 2)
                return false;
            var first = SplineBasis.FindSpan(spline.Knots, spline.Degree, range.Min);
            var last = SplineBasis.FindSpan(spline.Knots, spline.Degree, range.Max, SplineKnotSide.Left);
            if (last - first + spline.Degree + 1 > 16)
                return false;
            for (var span = first + 1; span <= last; span++)
                if (cuts[^1] < spline.Knots[span])
                    cuts.Add(spline.Knots[span]);
        }
        else if (source is not (Line3d or LineSegment3d or HermiteCurve3d))
            return false;
        cuts.Add(range.Max);
        return CertifiedCurveSegments.TryRead(curve, range, reversed: false, subdivisionDepth: 0, out nets) &&
            nets.Count == cuts.Count - 1;
    }

    private static double MaximumMagnitude(RoundedVector3d vector) =>
        Math.Max(vector.X.Magnitude, Math.Max(vector.Y.Magnitude, vector.Z.Magnitude));

    private static ReadOnlySpan<Point3d> ReadContactSupport(BSplineCurve curve, ParameterInterval range)
    {
        var first = SplineBasis.FindSpan(curve.Knots, curve.Degree, range.Min) - curve.Degree;
        var last = SplineBasis.FindSpan(curve.Knots, curve.Degree, range.Max, SplineKnotSide.Left);
        return curve.ControlPoints.Slice(first, last - first + 1);
    }
}
