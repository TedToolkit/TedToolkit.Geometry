// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the endpoint projection in solidcore/src/blend/fillet_executive/session/trace_reach.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Measures the additional along-edge trace reach required by backward-oblique side edges.</summary>
    /// <param name="edge">The guide edge ID in this snapshot.</param>
    /// <param name="railReach">The finite nonnegative perpendicular distance from the guide to the rail.</param>
    /// <param name="radius">The finite positive round radius or chamfer offset.</param>
    /// <param name="reach">The measured along-edge reach on success. Zero means there is no qualifying end.</param>
    /// <returns>True for a measured result. An open guide must have one or two distinct incident faces.</returns>
    /// <remarks>
    /// Only side edges of the guide's own faces contribute. A closed guide has zero reach.
    /// The calculation uses regular finite endpoint derivatives from the spans toward larger parameters and
    /// omits a direction when the derivative cannot be evaluated or unitized.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, rail reach, or radius is invalid.</exception>
    public bool TryGetBlendObliqueEndReach(BrepEdgeId edge, double railReach, double radius, out double reach)
    {
        const double effectiveZeroRadians = 1e-4 * Math.PI / 180;
        const double minimumSlopeSine = 1e-3;
        reach = 0;
        if (!(railReach >= 0 && double.IsFinite(railReach)))
            throw new ArgumentOutOfRangeException(nameof(railReach));
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        var guide = RequireEdgeForQuery(edge);
        if (guide.StartVertex is not { } start || guide.EndVertex is not { } end || start == end)
            return true;

        var faces = new HashSet<BrepFaceId>();
        foreach (var use in GetRadialEdgeUses(edge))
            faces.Add(use.Face);
        if (faces.Count is < 1 or > 2)
            return false;

        var sides = new HashSet<BrepEdgeId>();
        foreach (var face in faces)
            sides.UnionWith(GetFaceEdgeIds(face));
        sides.Remove(edge);

        var farthest = 0d;
        AddContributions(start, atStart: true);
        AddContributions(end, atStart: false);
        if (farthest == 0)
            return true;
        var result = 2 * farthest + radius;
        if (!double.IsFinite(result))
            return false;
        reach = result;
        return true;

        void AddContributions(BrepVertexId vertex, bool atStart)
        {
            if (!TryReadObliqueReachTangent(guide, atStart, out var guideDirection))
                return;
            foreach (var id in sides)
            {
                var side = GetEdge(id);
                if (side.StartVertex == side.EndVertex || side.StartVertex != vertex && side.EndVertex != vertex ||
                    !TryReadObliqueReachTangent(side, side.StartVertex == vertex, out var sideDirection))
                    continue;
                var backward = -sideDirection.Dot(guideDirection);
                var sine = Math.Sqrt(sideDirection.Cross(guideDirection).LengthSquared);
                if (!(backward > 0 && sine > effectiveZeroRadians))
                    continue;
                var projection = railReach * (backward / Math.Max(sine, minimumSlopeSine));
                if (double.IsFinite(projection))
                    farthest = Math.Max(farthest, projection);
            }
        }
    }

    private static bool TryReadObliqueReachTangent(BrepEdge edge, bool atStart, out Vector3d tangent)
    {
        tangent = default;
        try
        {
            // Native Side::Left selects the span starting at a knot at either end of the interval.
            var parameter = EdgeEvaluationParameter(edge, atStart ? edge.Interval.Min : edge.Interval.Max);
            var derivative = edge.Curve.EvaluateJet(parameter, SplineKnotSide.Right).FirstDerivative;
            var lengthSquared = derivative.LengthSquared;
            if (!(lengthSquared >= 1e-24 && double.IsFinite(lengthSquared)))
                return false;
            var unit = lengthSquared == 1 ? derivative : derivative.Divide(Math.Sqrt(lengthSquared));
            tangent = atStart ? unit : unit.Scale(-1);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }
    }
}
