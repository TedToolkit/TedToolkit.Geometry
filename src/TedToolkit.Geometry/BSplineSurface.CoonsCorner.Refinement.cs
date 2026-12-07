// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts refine_to_spans, grade_corner_spans and project_coons_side_rows in SolidCore.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static BSplineSurface RefineCornerSpans(BSplineSurface patch, int spans) =>
        patch.InsertKnotsU(ReadCornerRefinementKnots(patch.KnotsU, spans))
            .InsertKnotsV(ReadCornerRefinementKnots(patch.KnotsV, spans));

    private static double[] ReadCornerRefinementKnots(ReadOnlySpan<double> knots, int spans)
    {
        var limit = (knots[^1] - knots[0]) / spans;
        var result = new List<double>();
        for (var i = 1; i < knots.Length; i++)
        {
            var width = knots[i] - knots[i - 1];
            var count = (int)Math.Ceiling(width / limit - 1e-9);
            for (var j = 1; j < count; j++)
                result.Add(knots[i - 1] + width * j / count);
        }
        return result.ToArray();
    }

    private static BSplineSurface GradeCornerSpans(BSplineSurface patch, CornerPatchSide[] sides, int grade)
    {
        if (grade == 0)
            return patch;
        // A marked side contributes knots in the parameter direction of its
        // unmarked neighbours at the corners, where their angle is transferred.
        var left = sides[0].IsFaceSide;
        var bottom = sides[1].IsFaceSide;
        var right = sides[2].IsFaceSide;
        var top = sides[3].IsFaceSide;
        var knotsU = CornerHalvings(patch.KnotsU, left && (!bottom || !top), right && (!bottom || !top), grade);
        var knotsV = CornerHalvings(patch.KnotsV, bottom && (!left || !right), top && (!left || !right), grade);
        return patch.InsertKnotsU(knotsU).InsertKnotsV(knotsV);

        static double[] CornerHalvings(ReadOnlySpan<double> knots, bool start, bool end, int grade)
        {
            var result = new SortedSet<double>();
            if (start)
            {
                var next = knots.IndexOfAnyExcept(knots[0]);
                var width = knots[next] - knots[0];
                for (var i = 1; i <= grade; i++)
                    result.Add(knots[0] + Math.ScaleB(width, -i));
            }
            if (end)
            {
                var previous = knots.LastIndexOfAnyExcept(knots[^1]);
                var width = knots[^1] - knots[previous];
                for (var i = 1; i <= grade; i++)
                    result.Add(knots[^1] - Math.ScaleB(width, -i));
            }
            result.Remove(knots[0]);
            result.Remove(knots[^1]);
            return result.ToArray();
        }
    }

    private static BSplineSurface? ProjectCornerSideRows(BSplineSurface patch, CornerPatchSide[] sides, bool useFaceSides)
    {
        var countU = patch.ControlPointCountU;
        var countV = patch.ControlPointCountV;
        if (countU < 5 || countV < 5)
            return null;
        var points = patch.ControlPoints.ToArray();
        var normals = new Vector3d[4][];
        for (var side = 0; side < sides.Length; side++)
        {
            if (sides[side].Trace is not { } trace)
            {
                normals[side] = [];
                continue;
            }
            var alongU = (side & 1) == 1;
            var knots = alongU ? patch.KnotsU : patch.KnotsV;
            var count = alongU ? countU : countV;
            var degree = alongU ? patch.DegreeU : patch.DegreeV;
            normals[side] = new Vector3d[count];
            for (var i = 1; i < count - 1; i++)
            {
                var sum = 0d;
                for (var j = 1; j <= degree; j++)
                    sum += knots[i + j];
                var uv = trace.EvaluateUv(sum / degree);
                if (!trace.Surface.TryEvaluateNormal(uv.X, uv.Y, out normals[side][i], SplineKnotSide.Right, SplineKnotSide.Right))
                    return null;
            }
        }

        for (var u = 1; u < countU - 1; u++)
        for (var v = 1; v < countV - 1; v++)
        {
            var i = u * countV + v;
            var acrossU = u == 1 ? 0 : u == countU - 2 ? 2 : -1;
            var acrossV = v == 1 ? 1 : v == countV - 2 ? 3 : -1;
            var a = PlaneAt(acrossU, v, (acrossU == 0 ? 0 : countU - 1) * countV + v, points[i]);
            var b = PlaneAt(acrossV, u, u * countV + (acrossV == 1 ? 0 : countV - 1), points[i]);
            if (a is { } first && b is { } second && first.IsFace == second.IsFace)
            {
                var sign = first.Normal.Dot(second.Normal) < 0 ? -1 : 1;
                if (first.Normal.Add(second.Normal.Scale(sign)).TryNormalizeDirection(out var mean))
                {
                    var distance = .5 * (mean.Dot(first.Normal) * first.Distance + mean.Dot(second.Normal) * second.Distance);
                    points[i] = points[i].Along(mean, -distance);
                }
            }
            else if ((b is { IsFace: true } ? b : a ?? b) is { } plane)
            {
                points[i] = points[i].Along(plane.Normal, -plane.Distance);
            }
        }
        return new(patch.DegreeU, patch.DegreeV, points, patch.KnotsU, patch.KnotsV);

        CornerProjectionPlane? PlaneAt(int side, int station, int anchor, Point3d point)
        {
            if (side < 0 || normals[side].Length == 0)
                return null;
            var normal = normals[side][station];
            return new(normal, normal.Dot(point.OffsetFrom(patch.ControlPoints[anchor])), useFaceSides && sides[side].IsFaceSide);
        }
    }

    private readonly record struct CornerProjectionPlane(Vector3d Normal, double Distance, bool IsFace);
}
