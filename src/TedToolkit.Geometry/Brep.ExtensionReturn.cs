// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::runs_back_through_nothing and
// cuts_the_face to a one-span rational strip on a separated side.

using Exact = TedToolkit.Geometry.BooleanSplineExactRational;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // A positive-weight surface remains in the convex hull of its poles.
    // First certify the common source and a clamped knot at the join. Each
    // interior station of the new span then has a positive coefficient on
    // at least one new row, even arbitrarily close to the shared boundary.
    private static bool HasSeparatedRationalRunout(BSplineSurface source, BSplineSurface grown, bool atStart,
        CancellationToken cancellationToken)
    {
        var degree = source.DegreeU;
        var rows = source.ControlPointCountU;
        var width = source.ControlPointCountV;
        if (source.Weights.IsEmpty || grown.Weights.IsEmpty || source.DegreeV != grown.DegreeV ||
            degree != grown.DegreeU || width != grown.ControlPointCountV ||
            grown.ControlPointCountU != rows + degree || !source.KnotsV.SequenceEqual(grown.KnotsV))
            return false;

        // One copy of the old clamped end leaves the knot vector, and
        // degree+1 copies of the new end enter. Reject a changed source clock.
        var old = source.KnotsU;
        var knots = grown.KnotsU;
        var end = atStart ? knots[0] : knots[^1];
        var shared = atStart ? knots[(degree + 1)..] : knots[..^(degree + 1)];
        var original = atStart ? old[1..] : old[..^1];
        if (!original.SequenceEqual(shared) || (atStart ? end >= old[0] : end <= old[^1]))
            return false;
        for (var i = 0; i <= degree; i++)
            if (atStart ? old[i] != old[0] || knots[i] != end : old[^(i + 1)] != old[^1] || knots[^(i + 1)] != end)
                return false;

        var offset = atStart ? degree * width : 0;
        var count = source.ControlPoints.Length;
        var extra = atStart ? 0 : count;
        var joint = atStart ? 0 : count - width;
        for (var i = 0; i < count; i++)
        {
            if ((i & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            if (source.ControlPoints[i] != grown.ControlPoints[offset + i] ||
                source.Weights[i] != grown.Weights[offset + i] || !(source.Weights[i] > 0))
                return false;
        }

        for (var axis = 0; axis < 3; axis++)
        {
            var level = Coordinate(source.ControlPoints[joint], axis);
            var first = Coordinate(grown.ControlPoints[extra], axis);
            if (first == level)
                continue;
            var above = first > level;
            if (Separate(axis, level, above))
                return true;
        }
        // In an oblique chart no coordinate need be constant on the
        // seam. Project the first new ruling perpendicular to the seam
        // chord. A single plane then has to contain every seam pole and
        // strictly separate all the others. A zero projection proves nothing.
        var start = source.ControlPoints[joint];
        var chord = RunoutVector(source.ControlPoints[joint + width - 1], start);
        var run = RunoutVector(grown.ControlPoints[extra], start);
        var size = RunoutProduct(chord, chord);
        var skew = RunoutProduct(run, chord);
        var normal = (X: size * run.X - skew * chord.X, Y: size * run.Y - skew * chord.Y,
            Z: size * run.Z - skew * chord.Z);
        if (normal.X.IsZero && normal.Y.IsZero && normal.Z.IsZero)
            return false;
        for (var i = 0; i < count; i++)
        {
            if ((i & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var sign = RunoutProduct(normal, RunoutVector(source.ControlPoints[i], start)).CompareTo(default);
            if (i >= joint && i < joint + width ? sign != 0 : sign >= 0)
                return false;
        }
        for (var i = extra; i < extra + degree * width; i++)
        {
            if ((i & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            if (!(grown.Weights[i] > 0) || RunoutProduct(normal, RunoutVector(grown.ControlPoints[i], start)) <= default(Exact))
                return false;
        }
        return true;

        bool Separate(int axis, double level, bool above)
        {
            for (var i = 0; i < count; i++)
            {
                if ((i & 255) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                var value = Coordinate(source.ControlPoints[i], axis);
                if (i >= joint && i < joint + width)
                {
                    if (value != level)
                        return false;
                }
                else if (above ? value >= level : value <= level)
                    return false;
            }
            for (var i = extra; i < extra + degree * width; i++)
            {
                if ((i & 255) == 0)
                    cancellationToken.ThrowIfCancellationRequested();
                var value = Coordinate(grown.ControlPoints[i], axis);
                if (!(grown.Weights[i] > 0) || (above ? value <= level : value >= level))
                    return false;
            }
            return true;
        }

        static double Coordinate(Point3d p, int axis) => axis switch { 0 => p.X, 1 => p.Y, _ => p.Z };
    }
    // Compare the exact binary coordinates. Rounding a small negative
    // distance to zero would silently move the seam onto another plane.
    private static (Exact X, Exact Y, Exact Z) RunoutVector(Point3d p, Point3d q) =>
        (Exact.FromDouble(p.X) - Exact.FromDouble(q.X), Exact.FromDouble(p.Y) - Exact.FromDouble(q.Y),
            Exact.FromDouble(p.Z) - Exact.FromDouble(q.Z));

    private static Exact RunoutProduct((Exact X, Exact Y, Exact Z) a, (Exact X, Exact Y, Exact Z) b) =>
        a.X * b.X + a.Y * b.Y + a.Z * b.Z;
}
