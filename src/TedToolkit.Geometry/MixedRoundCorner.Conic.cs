// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the inflection conic construction from SolidCore's blend_corner/mixed.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

internal static partial class MixedRoundCorner
{
    internal static bool TryCreateInflectionConic(Point3d crossing, Point3d vertex, Vector3d planeNormal, Vector3d alongConvexEdge,
        CurveDerivatives3d convexTrim, CurveDerivatives3d concaveTrim, bool chamfer, [NotNullWhen(true)] out BSplineCurve? conic)
    {
        const double solveTolerance = 1e-12;
        conic = null;
        if (!planeNormal.TryNormalizeDirection(out var normal) ||
            !InPlane(alongConvexEdge).TryUnitize(out var arrival) ||
            !InPlane(convexTrim.FirstDerivative).TryUnitize(out var convex) ||
            !InPlane(concaveTrim.FirstDerivative).TryUnitize(out var concave))
            return false;

        var departure = convex.Add(concave);
        if (!chamfer)
        {
            var speedSquared1 = convexTrim.FirstDerivative.LengthSquared;
            var speedSquared2 = concaveTrim.FirstDerivative.LengthSquared;
            var offDiagonal = convex.Dot(arrival);
            var determinant = 1 - offDiagonal * offDiagonal;
            if (speedSquared1 <= solveTolerance || speedSquared2 <= solveTolerance || determinant <= solveTolerance)
                return false;
            var curvature1 = convexTrim.SecondDerivative.Dot(normal) / speedSquared1;
            var curvature2 = concaveTrim.SecondDerivative.Dot(normal) / speedSquared2;
            var lambda = (concave.Dot(convex) - concave.Dot(arrival) * offDiagonal) / determinant;
            var crossCurvature = lambda * curvature1;
            // A positive root puts the departure tangent between the two trim tangents.
            var discriminant = crossCurvature * crossCurvature - curvature1 * curvature2;
            if (!(discriminant >= 0) || Math.Abs(curvature2) <= solveTolerance)
                return false;
            var root = Math.Sqrt(discriminant);
            var a = (-crossCurvature - root) / curvature2;
            var b = (-crossCurvature + root) / curvature2;
            var mix = a > 0 && b > 0 ? Math.Min(a, b) : Math.Max(a, b);
            if (!(mix > 0))
                return false;
            departure = convex.Add(concave.Scale(mix));
        }

        if (!departure.TryUnitize(out var leaving))
            return false;
        var cosine = Math.Clamp(leaving.Dot(arrival), -1, 1);
        var determinantOfTangents = 1 - cosine * cosine;
        if (determinantOfTangents <= solveTolerance)
            return false;
        var chord = vertex.OffsetFrom(crossing);
        var x = leaving.Dot(chord);
        var y = arrival.Dot(chord);
        var distanceFromCrossing = (x - y * cosine) / determinantOfTangents;
        var distanceToVertex = (y - x * cosine) / determinantOfTangents;
        if (!(distanceFromCrossing > 0 && distanceToVertex > 0))
            return false;

        var middle = crossing.Along(leaving, distanceFromCrossing);
        var weight = Math.Sqrt((1 + cosine) * .5);
        if (!crossing.IsFinite || !vertex.IsFinite || !middle.IsFinite)
            return false;
        conic = new(2, [crossing, middle, vertex], [0, 0, 0, 1, 1, 1], [1, weight, 1]);
        return true;

        Vector3d InPlane(Vector3d vector) => vector.Subtract(normal.Scale(vector.Dot(normal)));
    }
}
