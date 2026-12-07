// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/mesher/mod.rs::{collapsed_at_pole, point_loop_has_area, plan_face}.

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private BrepLoopId[] OmitEmptyPoleLoops(BrepFaceId face, BSplineSurface surface, BrepLoopId[] loops, double chord)
        {
            if (!loops.Skip(1).Any(id => body.GetLoop(id).Edges.IsEmpty))
                return loops;
            var chart = PeriodicFaceChart.FromSurface(surface);
            var alongU = chart.UPeriod > 0;
            if (alongU == (chart.VPeriod > 0))
                return loops;

            List<BrepLoopId>? kept = null;
            for (var i = 1; i < loops.Length; i++)
            {
                if (IsEmptyPoleLoop(face, surface, body.GetLoop(loops[i]), alongU, chord))
                    kept ??= [.. loops.AsSpan(0, i)];
                else
                    kept?.Add(loops[i]);
            }
            return kept?.ToArray() ?? loops;
        }

        private bool IsEmptyPoleLoop(BrepFaceId face, BSplineSurface surface, BrepLoop loop, bool alongU, double chord)
        {
            if (!loop.Edges.IsEmpty || loop.TrimCount == 0 || loop.GetTrim(0).SingularVertex is not { } pole)
                return false;
            var domain = surface.ActiveSurfaceBounds;
            var along = alongU ? domain.U : domain.V;
            var across = alongU ? domain.V : domain.U;
            var first = default(Point2d);
            var previous = default(Point2d);
            var increasing = false;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.SingularVertex != pole || trim.ParameterCurve is not
                    (LineSegment3d { Start.Z: 0, End.Z: 0 } or BSplineCurve2d { Degree: 1, ControlPoints.Length: 2 }))
                    return false;

                var start = body.EvaluateParameterTrim(trim, 0);
                var end = body.EvaluateParameterTrim(trim, 1);
                if (i == 0)
                {
                    first = start;
                    increasing = Along(end) > Along(start);
                }
                else if (start != previous)
                    return false;
                if (!along.Contains(Along(start)) || !along.Contains(Along(end)) ||
                    Across(start) != Across(first) || Across(end) != Across(first) ||
                    !(increasing ? Along(start) < Along(end) : Along(start) > Along(end)))
                    return false;
                previous = end;
            }

            var fixedParameter = Across(first);
            if ((fixedParameter != across.Min && fixedParameter != across.Max) ||
                (Along(first), Along(previous)) != (increasing ? (along.Min, along.Max) : (along.Max, along.Min)))
                return false;

            var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
            if (!surface.TryClassifyCollapsedIsocurve(axis, fixedParameter, out var collapsed) || !collapsed)
                return false;
            var isocurve = alongU ? surface.CreateIsoCurveAtV(fixedParameter) : surface.CreateIsoCurveAtU(fixedParameter);
            var vertex = body.GetVertex(pole);
            var reach = Math.Min(chord, Math.Max(body.Tolerance, vertex.Tolerance));
            if (!isocurve.TryBoundDistanceToPoint(along, vertex.Point, out var distance) || !(distance <= reach))
                return false;

            // Read the natural face loop, as when building its chart. Its material is on the
            // left: increasing U points toward higher V, and increasing V toward lower U.
            var leftIsHigher = increasing == alongU;
            if (leftIsHigher != (fixedParameter == across.Max))
                throw Unsupported(face.Index, "a collapsed pole loop has the active patch on its left");
            return true;

            double Along(Point2d uv) => alongU ? uv.X : uv.Y;
            double Across(Point2d uv) => alongU ? uv.Y : uv.X;
        }
    }
}
