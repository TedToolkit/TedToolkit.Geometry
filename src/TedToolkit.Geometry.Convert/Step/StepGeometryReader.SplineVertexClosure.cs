// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the shared-vertex test in solidcore-step/src/assembly.rs::face_pcurves.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static void RequireSplineVertexClosure(ulong faceId, BSplineSurface spline, LoopRecord loop,
        StepFaceTopology topology, double tolerance)
    {
        if (!spline.Weights.IsEmpty)
            return;
        var alongU = spline.DegreeU == 2 && IsClampedBezier(spline.KnotsU);
        var alongV = spline.DegreeV == 2 && IsClampedBezier(spline.KnotsV);
        if (!alongU && !alongV || SplineClosure.GetClosedAxes(spline) != (false, false))
            return;

        var ((u0, u1), (v0, v1)) = (spline.DomainU, spline.DomainV);
        var countV = spline.ControlPointCountV;
        var controls = spline.ControlPoints;
        for (var i = 0; i < loop.Trims.Length; i++)
        {
            var current = loop.Trims[i];
            var next = loop.Trims[(i + 1) % loop.Trims.Length];
            // Existing pole joins have already made their connection explicit.
            if (current.Edge is not { } currentIndex || next.Edge is not { } nextIndex || currentIndex == nextIndex)
                continue;
            var edge = topology.Edges[currentIndex];
            var other = topology.Edges[nextIndex];
            var vertexId = current.IsReversed ? edge.StartVertex : edge.EndVertex;
            if (vertexId is not int vertex || vertex != (next.IsReversed ? other.EndVertex : other.StartVertex))
                continue;

            var end = TrimEnd(current, start: false);
            var start = TrimEnd(next, start: true);
            int first;
            int stride;
            // Limit this check to a full natural side between opposite chart corners.
            // A clamped fixed axis gives the exact spatial quadratic control row.
            if (alongV && start.X == end.X && OppositeEnds(start.Y, end.Y, v0, v1) &&
                OnClampedEnd(start.X, u0, u1, spline.KnotsU))
            {
                first = start.X == u0 ? 0 : (spline.ControlPointCountU - 1) * countV;
                stride = 1;
            }
            else if (alongU && start.Y == end.Y && OppositeEnds(start.X, end.X, u0, u1) &&
                OnClampedEnd(start.Y, v0, v1, spline.KnotsV))
            {
                first = start.Y == v0 ? 0 : countV - 1;
                stride = countV;
            }
            else
                continue;

            var corner = topology.Vertex(vertex);
            var point = CoordinateConversion.Read(corner.Point);
            var reach = Math.Max(tolerance, corner.Tolerance);
            if (!FitsVertex(Difference(controls[first]), Difference(controls[first + stride]),
                    Difference(controls[first + 2 * stride]), reach, remainingDepth: 8))
                throw new StepGeometryException(faceId,
                    "The spline face bound crosses a side that neither closes nor collapses to a point within the vertex tolerance.");

            RoundedVector3d Difference(Point3d control) =>
                control == point ? default : new RoundedVector3d(control) - new RoundedVector3d(point);
        }
    }

    private static bool FitsVertex(RoundedVector3d start, RoundedVector3d middle, RoundedVector3d end,
        double reach, int remainingDepth)
    {
        if (!Within(start, reach) || !Within(end, reach))
            return false;
        // The ball is convex. A hull whose rounded controls are all inside certifies its whole span.
        if (Within(middle, reach))
            return true;
        if (remainingDepth == 0)
            return false;

        var left = (start + middle) * .5;
        var right = (middle + end) * .5;
        var half = (left + right) * .5;
        if (!Within(half, reach))
            return false;
        return FitsVertex(start, left, half, reach, remainingDepth - 1) &&
            FitsVertex(half, right, end, reach, remainingDepth - 1);

        static bool Within(RoundedVector3d offset, double limit) => offset.ScaledLength().High <= limit;
    }

    private static bool IsClampedBezier(ReadOnlySpan<double> knots) =>
        knots is [var a, var b, var low, var high, var c, var d] && a == low && b == low && c == high && d == high && low < high;

    private static bool OppositeEnds(double a, double b, double low, double high) =>
        (a == low && b == high) || (a == high && b == low);

    private static bool OnClampedEnd(double value, double low, double high, ReadOnlySpan<double> knots) =>
        (value == low && knots[0] == low) || (value == high && knots[^1] == high);
}
