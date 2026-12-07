// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts degen_segs in nurbs/crv_nurb.rs and remove_degen_segs in nurbs/crv_tool/p2.rs.

namespace TedToolkit.Geometry;

internal static class SplineDegenerateSpans
{
    internal static ParameterInterval[] Find(HomogeneousBSplineCurve curve, double tolerance)
    {
        SplineTrim.ValidateTolerance(tolerance);
        var result = new List<ParameterInterval>();
        var start = curve.DomainStart;
        var runLength = 0d;
        foreach (var end in curve.Knots)
        {
            if (end <= start)
                continue;
            if (end > curve.DomainEnd)
                break;
            var a = curve.Evaluate(start, SplineKnotSide.Right);
            var b = curve.Evaluate(end, SplineKnotSide.Left);
            var interval = new ParameterInterval(start, end);
            var length = a.OffsetFrom(b).Length <= tolerance ? curve.GetArcLength(interval) : double.PositiveInfinity;
            if (length > tolerance)
                runLength = 0;
            else if (runLength > 0 && runLength + length <= tolerance && result[^1].Max == start &&
                     SplineBasis.ReadKnotMultiplicity(curve.Knots, start) <= curve.Degree)
            {
                result[^1] = new(result[^1].Min, end);
                runLength += length;
            }
            else
            {
                result.Add(interval);
                runLength = length;
            }
            start = end;
        }
        return result.ToArray();
    }

    internal static (HomogeneousBSplineCurve Curve, int RemovedCount) Remove(HomogeneousBSplineCurve curve, double tolerance)
    {
        SplineTrim.ValidateTolerance(tolerance);
        if (curve.ControlPoints.Length <= curve.Degree + 1 || curve.Degree == 0 ||
            HasPositionalBreak(curve))
            return (curve, 0);
        var removed = Find(curve, tolerance);
        if (removed.Length == 0)
            return (curve, 0);

        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (removed.Length == 1 && removed[0] == domain)
            return (curve, 0);
        var parts = Partition(domain, removed);
        if (parts.All(part => part.Removed))
        {
            var (simplified, count) = curve.RemoveKnots(tolerance);
            return count == 0 ? (curve, 0) : (simplified, removed.Length);
        }
        ContractRemovedIntervals(parts, domain);
        var clamped = curve.Knots[0] == domain.Min && curve.Knots[^1] == domain.Max ? curve : curve.Extract(domain);
        return (Rebuild(clamped, parts, domain), removed.Length);
    }

    private static bool HasPositionalBreak(HomogeneousBSplineCurve curve)
    {
        var knots = curve.Knots;
        for (var i = curve.Degree + 1; i < knots.Length - curve.Degree - 1; i++)
            if (knots[i] > curve.DomainStart && knots[i] < curve.DomainEnd && knots[i] == knots[i - curve.Degree])
                return true;
        return false;
    }

    private static List<Part> Partition(ParameterInterval domain, ParameterInterval[] removed)
    {
        var parts = new List<Part>();
        var previous = domain.Min;
        foreach (var interval in removed)
        {
            if (previous < interval.Min)
                parts.Add(new(new(previous, interval.Min), Removed: false));
            if (parts.Count > 0 && parts[^1].Removed)
                parts[^1] = new(new(parts[^1].Source.Min, interval.Max), Removed: true);
            else
                parts.Add(new(interval, Removed: true));
            previous = interval.Max;
        }
        if (previous < domain.Max)
            parts.Add(new(new(previous, domain.Max), Removed: false));
        return parts;
    }

    private static void ContractRemovedIntervals(List<Part> parts, ParameterInterval domain)
    {
        var maximum = .00005 * domain.Length;
        for (var i = 0; i < parts.Count; i++)
        {
            var part = parts[i];
            if (!part.Removed || part.Target.Length <= maximum)
                continue;
            var old = part.Target;
            var middle = double.Lerp(old.Min, old.Max, .5);
            var lower = old.Min == domain.Min ? domain.Min :
                old.Max == domain.Max ? domain.Max - maximum : middle - .499 * maximum;
            var upper = old.Max == domain.Max ? domain.Max :
                old.Min == domain.Min ? domain.Min + maximum : middle + .499 * maximum;

            for (var j = 0; j < parts.Count; j++)
            {
                var previous = parts[j];
                var target = previous.Target;
                var adjusted = j == i ? new(lower, upper) : new ParameterInterval(Map(target.Min), Map(target.Max));
                parts[j] = previous with { Target = adjusted };
            }

            double Map(double parameter)
            {
                if (parameter == old.Min)
                    return lower;
                if (parameter == old.Max)
                    return upper;
                if (parameter == domain.Min || parameter == domain.Max)
                    return parameter;
                return parameter < old.Min
                    ? double.Lerp(domain.Min, lower, (parameter - domain.Min) / (old.Min - domain.Min))
                    : double.Lerp(upper, domain.Max, (parameter - old.Max) / (domain.Max - old.Max));
            }
        }
    }

    private static HomogeneousBSplineCurve Rebuild(HomogeneousBSplineCurve curve, List<Part> parts, ParameterInterval domain)
    {
        var degree = curve.Degree;
        var controls = new List<HomogeneousPoint3d>();
        var knots = new List<double>();
        for (var i = 0; i < parts.Count; i++)
        {
            var part = parts[i];
            if (part.Removed)
                continue;
            var piece = curve.Extract(part.Source).Reparameterize(part.Target);
            var pieceKnots = piece.Knots.ToArray();
            var pieceControls = piece.ControlPoints.ToArray();

            if (i > 0)
                ReplaceBoundary(parts[i - 1], start: true);
            if (i + 1 < parts.Count)
                ReplaceBoundary(parts[i + 1], start: false);

            if (controls.Count == 0)
            {
                controls.AddRange(pieceControls);
                knots.AddRange(pieceKnots);
            }
            else
            {
                // Both retained pieces now share the control and parameter of the removed run's midpoint.
                controls.AddRange(pieceControls.AsSpan(1));
                knots.RemoveAt(knots.Count - 1);
                knots.AddRange(pieceKnots.AsSpan(degree + 1));
            }

            void ReplaceBoundary(Part removed, bool start)
            {
                var atStart = removed.Source.Min == domain.Min;
                var atEnd = removed.Source.Max == domain.Max;
                var parameter = atStart ? domain.Min : atEnd ? domain.Max :
                    double.Lerp(removed.Target.Min, removed.Target.Max, .5);
                var control = atStart ? curve.ControlPoints[0] : atEnd ? curve.ControlPoints[^1] :
                    curve.EvaluateHomogeneous(double.Lerp(removed.Source.Min, removed.Source.Max, .5));
                if (start)
                {
                    pieceKnots.AsSpan(0, degree + 1).Fill(parameter);
                    pieceControls[0] = control;
                }
                else
                {
                    pieceKnots.AsSpan(^(degree + 1)).Fill(parameter);
                    pieceControls[^1] = control;
                }
            }
        }
        return new(degree, System.Runtime.InteropServices.CollectionsMarshal.AsSpan(controls),
            System.Runtime.InteropServices.CollectionsMarshal.AsSpan(knots));
    }

    private readonly record struct Part(ParameterInterval Source, bool Removed)
    {
        public ParameterInterval Target { get; init; } = Source;
    }
}
