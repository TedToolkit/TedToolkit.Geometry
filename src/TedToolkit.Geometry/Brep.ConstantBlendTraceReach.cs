// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constant-radius reach calculation in solidcore/src/blend/fillet_executive/session/trace_reach.rs.

namespace TedToolkit.Geometry;

/// <summary>The model-space distances requested when tracing a constant-radius round.</summary>
/// <param name="RailDistance">The estimated perpendicular distance from the guide to its rail.</param>
/// <param name="AcrossEdge">The desired reach across the guide.</param>
/// <param name="AlongEdge">The reach past a backward-oblique guide end, or zero.</param>
public readonly record struct ConstantBlendTraceReach(double RailDistance, double AcrossEdge, double AlongEdge);

public sealed partial class Brep
{
    /// <summary>Measures the desired trace reach for a constant-radius round on a selected guide edge.</summary>
    /// <param name="edge">The guide edge with two distinct support faces in this snapshot.</param>
    /// <param name="radius">The finite positive round radius.</param>
    /// <param name="reach">The measured rail distance and desired trace reaches on success.</param>
    /// <returns>True when the two regular plane or spline supports yield finite reaches.</returns>
    /// <remarks>
    /// Seven interior stations sample the acute angle between the natural support normals. The smallest
    /// measured angle is floored at one degree. A station without a closest point contributes no angle.
    /// If all stations are skipped, the calculation uses a right angle. Ambiguous closest points prevent
    /// a result. Each spline axis must have degree at most 17, matching outermost and active domain
    /// endpoints, and terminal spans that the native evaluator retains.
    /// The returned distances are independent of a solver's current chart extension.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The guide edge ID or radius is invalid.</exception>
    /// <exception cref="ArithmeticException">An evaluation or closest-point search exceeded numerical precision.</exception>
    public bool TryGetConstantBlendTraceReach(BrepEdgeId edge, double radius, out ConstantBlendTraceReach reach)
    {
        reach = default;
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        var guide = RequireEdgeForQuery(edge);
        if (!(guide.Interval.Length > 0 && double.IsFinite(guide.Interval.Length)) ||
            GetRadialEdgeUses(edge) is not [var firstUse, var secondUse] || firstUse.Face == secondUse.Face)
            return false;

        var first = GetFace(firstUse.Face);
        var second = GetFace(secondUse.Face);
        if (!HasNaturalTraceSupport(first) || !HasNaturalTraceSupport(second))
            return false;

        var firstSupport = new BrepFaceSurface3d(first);
        var secondSupport = new BrepFaceSurface3d(second);
        var angle = Math.PI / 2;
        for (var i = 1; i < 8; i++)
        {
            var parameter = EdgeEvaluationParameter(guide, guide.Interval.Evaluate(i / 8d));
            var point = guide.Curve.Evaluate(parameter);
            if (!first.NurbsForm.TryDropPoint(point, out var firstDrop) ||
                !second.NurbsForm.TryDropPoint(point, out var secondDrop))
                continue;
            if (firstDrop.HasMultipleSolutions || secondDrop.HasMultipleSolutions ||
                !firstSupport.TryGetNormal(firstDrop.Parameters, out var firstNormal) ||
                !secondSupport.TryGetNormal(secondDrop.Parameters, out var secondNormal))
                return false;
            // The face-spline evaluator selects the spans toward larger parameters in both axes.
            angle = Math.Min(angle, Math.Acos(Math.Min(1, Math.Abs(firstNormal.Dot(secondNormal)))));
        }

        angle = Math.Max(angle, Math.PI / 180);
        var tangent = Math.Tan(angle / 2);
        var rail = radius / tangent;
        var across = (2 / tangent + 1) * radius;
        if (!double.IsFinite(rail) || !double.IsFinite(across) ||
            !TryGetBlendObliqueEndReach(edge, rail, radius, out var along))
            return false;
        reach = new(rail, across, along);
        return true;
    }

    private static bool HasNaturalTraceSupport(BrepFace face)
    {
        if (face.SurfaceLabel is not null || face.ProceduralBlend is not null || face.ProceduralSweep is not null ||
            face.DraftedSurface is not null || face.ScrewSweepDefinition is not null)
            return false;
        var form = face.NurbsForm;
        return HasRegularNaturalTraceAxis(form.KnotsU, form.DegreeU) &&
            HasRegularNaturalTraceAxis(form.KnotsV, form.DegreeV);
    }

    private static bool HasRegularNaturalTraceAxis(ReadOnlySpan<double> knots, int degree)
    {
        const int nativeMaximumDegree = 17;
        const double nativeEndpointTolerance = 1e-12;
        var end = knots.Length - degree - 1;
        // The native drop searches to the outermost knots and its knot search can skip a narrow terminal span.
        return degree <= nativeMaximumDegree && knots[0] == knots[degree] && knots[^1] == knots[end] &&
            (end <= degree + 1 || (knots[degree + 1] >= knots[degree] + nativeEndpointTolerance &&
                knots[end] >= knots[end - 1] + nativeEndpointTolerance));
    }
}
