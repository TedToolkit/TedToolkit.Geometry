// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmCurve::GlobalCurveSelfIntersect and the same-curve traversal in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Finds contacts and coincidence intervals between distinct traversals of this spline.</summary>
    /// <param name="tolerance">A finite nonnegative model-space gap tolerance. A coordinate roundoff floor applies.</param>
    /// <param name="interval">A closed interval within the active domain, or null for the entire domain.</param>
    /// <returns>Contacts ordered by their parameter pairs and intervals on the earlier traversal paired with the later traversal.</returns>
    /// <remarks>A point interval is empty for this query. A closed seam has distinct parameters at its two ends.
    /// The two traversals of an overlap may meet at a shared boundary, such as the end of a retraced segment.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or interval is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or subdivision cannot be evaluated within double precision.</exception>
    public SplineCurveIntersections IntersectSelf(double tolerance = 1e-8, ParameterInterval? interval = null)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var domain = ValidatePairInterval(this, interval, nameof(interval));
        if (domain.Length == 0)
            return new([], []);

        var tree = CreateIntersectionTree(domain, partitionForSelfSearch: true);
        return IntersectTrees(this, tolerance, tree, tree);
    }

    private static bool HasContinuousAcutePath(IntersectionSpan first, IntersectionSpan second)
    {
        if (!second.Hull.End.OffsetFrom(first.Hull.Start).TryNormalizeDirection(out var axis))
            return false;
        var roundoff = 16 * PointQueryRoundoff * Math.Max(first.Hull.Bounds.MaximumMagnitude, second.Hull.Bounds.MaximumMagnitude);
        // Include the spans between the operands. A gap cannot have a local minimum along a
        // continuous run whose secants and tangents point into a common acute cone.
        for (var span = first; ; span = span.Next!)
        {
            if (!HasAcuteEdges(span.Hull, axis, roundoff))
                return false;
            if (ReferenceEquals(span, second))
                return true;
            if (span.Next is not { } next || span.Hull.End.OffsetFrom(next.Hull.Start).Length > roundoff)
                return false;
        }
    }

    private static bool HasAcuteEdges(IntersectionHull hull, Vector3d axis, double roundoff)
    {
        // Secants and tangents in the same cone have positive dot products. The rational basis
        // has positive weights, so its hodograph direction is also in the cone of control edges.
        var points = hull.Curve.ControlPoints;
        for (var i = 1; i < points.Length; i++)
        {
            var edge = points[i].OffsetFrom(points[i - 1]);
            if (edge.Length > roundoff && (!edge.TryNormalizeDirection(out var unit) || unit.Dot(axis) < .75))
                return false;
        }
        return true;
    }

    private static bool HasFixedDistanceSlope(IntersectionHull first, IntersectionHull second, double roundoff)
    {
        var controls = first.Curve.ControlPoints;
        var increasing = true;
        var decreasing = true;
        var hasDirection = false;
        // A separating projection for every control edge bounds the sign of the distance
        // derivative. The stationary-point search remains necessary when the sign can change.
        for (var i = 1; i < controls.Length; i++)
        {
            if (!controls[i].OffsetFrom(controls[i - 1]).TryNormalizeDirection(out var axis))
                continue;
            var min = double.PositiveInfinity;
            var max = double.NegativeInfinity;
            var otherMin = double.PositiveInfinity;
            var otherMax = double.NegativeInfinity;
            foreach (var point in controls)
            {
                var projected = point.OffsetFrom(first.Start).Dot(axis);
                min = Math.Min(min, projected);
                max = Math.Max(max, projected);
            }
            foreach (var point in second.Curve.ControlPoints)
            {
                var projected = point.OffsetFrom(first.Start).Dot(axis);
                otherMin = Math.Min(otherMin, projected);
                otherMax = Math.Max(otherMax, projected);
            }
            hasDirection = true;
            increasing &= min - otherMax > roundoff;
            decreasing &= otherMin - max > roundoff;
            if (!increasing && !decreasing)
                return false;
        }
        return hasDirection;
    }

    private static List<(BSplineCurve Curve, ParameterInterval Domain)> PartitionSelfSearchSpan(BSplineCurve curve, ParameterInterval domain)
    {
        var result = new List<(BSplineCurve, ParameterInterval)>();
        var hull = new IntersectionHull(curve);
        var roundoff = 16 * PointQueryRoundoff * hull.Bounds.MaximumMagnitude;
        if (IsResolved(hull))
        {
            result.Add((curve, domain));
            return result;
        }

        // Start with projected turning points so an isolated reversal is a shared boundary.
        var size = hull.Bounds.Size;
        var axis = size.X >= size.Y && size.X >= size.Z ? new Vector3d(1, 0, 0) :
            size.Y >= size.Z ? new Vector3d(0, 1, 0) : new Vector3d(0, 0, 1);
        var along = new double[curve.ControlPoints.Length];
        for (var i = 1; i < along.Length; i++)
            along[i] = curve.ControlPoints[i].OffsetFrom(hull.Start).Dot(axis) / hull.Bounds.MaximumLength;
        var weights = ScaleDirectedWeights(curve.Weights, along.Length);
        var previous = 0d;
        var pending = new Stack<IntersectionHull>();
        foreach (var parameter in DirectedStationaryParameters(0, 1, along, weights, curve.Weights.IsEmpty))
        {
            if (previous == parameter || domain.Evaluate(previous) == domain.Evaluate(parameter))
                continue;
            pending.Push(previous == 0 && parameter == 1 ? hull : new(curve.Extract(new(previous, parameter))));
            while (pending.TryPop(out var piece))
            {
                var pieceDomain = new ParameterInterval(domain.Evaluate(piece.Domain.Min), domain.Evaluate(piece.Domain.Max));
                if (IsResolved(piece))
                {
                    result.Add((piece.Curve.Reparameterize(new(0, 1)), pieceDomain));
                    continue;
                }
                var mid = pieceDomain.Evaluate(.5);
                if (!(pieceDomain.Min < mid && mid < pieceDomain.Max))
                    throw new ArithmeticException("A self-intersection span cannot be resolved on the source parameter grid.");
                var (left, right) = piece.Bisect();
                pending.Push(right);
                pending.Push(left);
            }
            previous = parameter;
        }
        return result;

        bool IsResolved(IntersectionHull candidate) => candidate.Bounds.MaximumLength <= roundoff ||
            candidate.Chord.TryNormalizeDirection(out var direction) && HasAcuteEdges(candidate, direction, roundoff);
    }
}
