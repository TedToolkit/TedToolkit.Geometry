// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the affine-boundary subset of solidcore-step/src/assembly.rs::measure_boundary_edges
// and solidcore/src/eval/pcurve.rs::boundary_covers.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private sealed partial class StepFaceTopology
    {
        private const double WholeBoundaryGapCap = 1e-3;
        private const double WholeBoundaryGapMargin = 3;
        private const double WholeBoundaryMaximumTolerance = 1;

        internal bool TryRecoverWholeBilinearBoundary(BSplineSurface patch, FaceBoundaryUse[] boundary,
            ParameterLoopUse[] uses, double tolerance, [NotNullWhen(true)] out LoopRecord? loop)
        {
            loop = null;
            if (uses.Length != 4 || tolerance > WholeBoundaryMaximumTolerance || patch is not
                { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
                !IsClampedLinear(patch.KnotsU) || !IsClampedLinear(patch.KnotsV))
                return false;

            var controls = patch.ControlPoints;
            ReadOnlySpan<Point3d> corners = [controls[0], controls[2], controls[3], controls[1]];
            if (!HasRegularBilinearChart(corners))
                return false;

            var ((u0, u1), (v0, v1)) = (patch.DomainU, patch.DomainV);
            ReadOnlySpan<Coordinate2> uv = [new(u0, v0), new(u1, v0), new(u1, v1), new(u0, v1)];
            var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
            Span<double> reaches = stackalloc double[4];
            Span<int> startVertices = stackalloc int[4];
            var seenSides = 0;
            var initialCorner = -1;
            var previousCorner = -1;
            var previousVertex = -1;
            for (var i = 0; i < uses.Length; i++)
            {
                var use = uses[i];
                var edge = Edges[use.Edge];
                var modeled = Modeled[use.Edge];
                if (use.AuthoredCurve is not null || boundary[i].SourceEdge is null ||
                    edge.CurveLabel is not null || edge.Tolerance > WholeBoundaryMaximumTolerance ||
                    modeled.Curve is not LineSegment3d segment ||
                    modeled.Interval.Min != 0 || modeled.Interval.Max != 1 ||
                    edge.StartVertex is not { } vertexStart || edge.EndVertex is not { } vertexEnd)
                    return false;

                var start = MatchBilinearCorner(segment.Start, corners, out var gapStart);
                var end = MatchBilinearCorner(segment.End, corners, out var gapEnd);
                if (start < 0 || end < 0)
                    return false;
                var side = (start + 1) % 4 == end ? start : (end + 1) % 4 == start ? end : -1;
                if (side < 0 || (seenSides & (1 << side)) != 0)
                    return false;
                seenSides |= 1 << side;

                var from = use.IsReversed ? end : start;
                var to = use.IsReversed ? start : end;
                var vertexFrom = use.IsReversed ? vertexEnd : vertexStart;
                var vertexTo = use.IsReversed ? vertexStart : vertexEnd;
                if (i == 0)
                    initialCorner = from;
                else if (previousCorner != from || previousVertex != vertexFrom || startVertices[..i].Contains(vertexFrom))
                    return false;
                startVertices[i] = vertexFrom;
                previousCorner = to;
                previousVertex = vertexTo;

                // Both curves are affine in the same edge parameter. The norm of their
                // difference anywhere on the side is bounded by the larger endpoint gap.
                var gap = Math.Max(gapStart, gapEnd);
                reaches[i] = gap == 0 ? 0 : double.BitIncrement(WholeBoundaryGapMargin * gap);
                trims.Add(new(use.Edge, null, use.IsReversed, new SplineCurve2dRecord(1, [uv[start], uv[end]], [0, 0, 1, 1])));
            }
            if (previousCorner != initialCorner || previousVertex != startVertices[0])
                return false;

            // Publish only after one distinct, connected use has been proved on every side.
            loop = new(trims.MoveToImmutable());
            for (var i = 0; i < uses.Length; i++)
                CoverSplineGap(uses[i].Edge, new(reaches[i], true));
            return true;
        }

        private static bool IsClampedLinear(ReadOnlySpan<double> knots) =>
            knots is [var a, var start, var end, var b] && a == start && b == end && start < end;

        private static bool HasRegularBilinearChart(ReadOnlySpan<Point3d> corners)
        {
            var p00 = new RoundedVector3d(corners[0]);
            var p10 = new RoundedVector3d(corners[1]);
            var p11 = new RoundedVector3d(corners[2]);
            var p01 = new RoundedVector3d(corners[3]);
            var u0 = p10 - p00;
            var u1 = p11 - p01;
            var v0 = p01 - p00;
            var v1 = p11 - p10;
            var normal = u0.Cross(v0);
            // The cross product of the two bilinear partials is affine over the patch.
            // These four projections prove a consistently oriented regular chart.
            return normal.Dot(normal).Low > 0 && u0.Cross(v1).Dot(normal).Low > 0 &&
                u1.Cross(v0).Dot(normal).Low > 0 && u1.Cross(v1).Dot(normal).Low > 0;
        }

        private static int MatchBilinearCorner(Point3d point, ReadOnlySpan<Point3d> corners, out double gap)
        {
            var found = -1;
            gap = 0;
            for (var i = 0; i < corners.Length; i++)
            {
                var distance = (new RoundedVector3d(point) - new RoundedVector3d(corners[i])).ScaledLength().High;
                if (!(distance <= WholeBoundaryGapCap))
                    continue;
                if (found >= 0)
                    return -1;
                found = i;
                gap = distance;
            }
            return found;
        }
    }
}
