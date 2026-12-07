// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the analytic and repeated SmPrimitiveCreation::CreateLinearSweep routes, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Translates spline profile curves into a boundary representation with one band per step.</summary>
    /// <param name="curves">The bounded profile curves. Closed planar loops can include holes or separate regions.</param>
    /// <param name="direction">The finite nonzero direction. Its magnitude does not affect the sweep.</param>
    /// <param name="distance">The finite signed displacement along the unit direction, per step.</param>
    /// <param name="repetitions">The number of translation steps, at most 4096 for a moving sweep. Capped sweeps require at least one.</param>
    /// <param name="capEnds">Whether to close the first and last planar profiles when they bound regions.</param>
    /// <param name="tolerance">The positive model-space distance for joining profile vertices.</param>
    /// <returns>The resulting solid, sheets, or stationary profile.</returns>
    /// <remarks>A single circular wall uses the native arc-length chart when the transverse end displacement
    /// fits within the model tolerance. The spline retains the supplied displacement and profile geometry.</remarks>
    /// <exception cref="ArgumentException">The profile is empty or degenerate, or the direction is invalid for a moving sweep.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance, repetitions, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A sweep transform or geometry exceeds double precision.</exception>
    public static Brep CreateLinearSweep(ReadOnlySpan<BSplineCurve> curves, Vector3d direction, double distance,
        int repetitions = 1, bool capEnds = true, double tolerance = 1e-5) =>
        CreateLinearSweepCore(curves, direction, distance, repetitions, capEnds, tolerance, null);

    private static Brep CreateLinearSweepCore(ReadOnlySpan<BSplineCurve> curves, Vector3d direction, double distance,
        int repetitions, bool capEnds, double tolerance, Func<BSplineCurve, IBrepFaceLabel?>? labelWall, bool analyticCaps = false)
    {
        if (repetitions < 0 || capEnds && repetitions == 0)
            throw new ArgumentOutOfRangeException(nameof(repetitions));
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (distance != 0)
            ValidateMovingSweepRepetitions(repetitions);
        if (!direction.TryNormalizeDirection(out var unit) && distance != 0)
            throw new ArgumentException("A moving sweep requires a finite nonzero direction.", nameof(direction));
        var step = unit.Scale(distance);
        if (!step.Scale(repetitions).IsFinite)
            throw new ArithmeticException("The final step exceeds the finite coordinate range.");
        var profile = PrepareSweepProfile(curves, tolerance, _ => step);
        var boundary = new SolidBoundary();
        if (repetitions == 0 && distance != 0)
            return boundary.BuildSweep();
        var first = AddStation(0);
        if (distance == 0)
        {
            if (profile.CapFrame is { } stationary)
                AddProfileCaps(boundary, profile, stationary, first.Edges, reverse: false, analytic: analyticCaps,
                    joinTouchingBoundaries: true);
            return boundary.BuildSweep();
        }

        if (capEnds && profile.CapFrame is { } baseFrame)
            AddProfileCaps(boundary, profile, baseFrame, first.Edges, reverse: false, analytic: analyticCaps,
                joinTouchingBoundaries: true);
        // A profile can visit the same vertex more than once. Each visit has its
        // own pair of adjacent walls and therefore its own sweep edge.
        int[]? nextInLoop = null;
        if (profile.LoopSizes.Length > 0 && profile.Edges.Length != profile.Vertices.Length)
        {
            nextInLoop = new int[profile.Edges.Length];
            var offset = 0;
            foreach (var count in profile.LoopSizes)
            {
                for (var i = 0; i < count; i++)
                    nextInLoop[offset + i] = offset + (i + 1) % count;
                offset += count;
            }
        }
        var current = first;
        for (var i = 0; i < repetitions; i++)
        {
            var following = AddStation(i + 1);
            var rails = new SweepVertex[nextInLoop?.Length ?? profile.Vertices.Length];
            for (var j = 0; j < rails.Length; j++)
            {
                var vertex = nextInLoop is null ? j : profile.Edges[j].Start;
                var start = current.Vertices[vertex];
                var end = following.Vertices[vertex];
                var rail = nextInLoop is null ? boundary.LineUse(start, end, default, new(1, 0, 0)).Edge :
                    boundary.AddEdge(new LineSegment3d(boundary.GetPoint(start), boundary.GetPoint(end)), new(0, 1), start, end);
                rails[j] = new(start, end, rail, null);
            }
            for (var j = 0; j < profile.Edges.Length; j++)
            {
                var edge = profile.Edges[j];
                var surface = CreateLinearWall(current.Curves[j], step, unit, Math.Abs(distance), repetitions == 1, tolerance);
                var start = nextInLoop is null ? edge.Start : j;
                var end = nextInLoop is null ? edge.End : nextInLoop[j];
                AddSweptFace(boundary, surface, rails[start], rails[end], current.Edges[j], following.Edges[j],
                    label: labelWall?.Invoke(current.Curves[j]));
            }
            current = following;
        }

        if (capEnds && profile.CapFrame is { } endFrame)
            AddProfileCaps(boundary, profile, endFrame.Translate(step.Scale(repetitions)), current.Edges, reverse: true,
                analytic: analyticCaps, joinTouchingBoundaries: true);
        return boundary.BuildSweep();

        (BrepVertexId[] Vertices, BrepEdgeId[] Edges, BSplineCurve[] Curves) AddStation(int index)
        {
            var offset = step.Scale(index);
            Point3d Shift(Point3d point) => point.Along(offset, 1);
            var vertices = Array.ConvertAll(profile.Vertices, point => boundary.AddVertex(Shift(point)));
            var edges = new BrepEdgeId[profile.Edges.Length];
            var spatial = new BSplineCurve[edges.Length];
            for (var j = 0; j < edges.Length; j++)
            {
                var edge = profile.Edges[j];
                spatial[j] = MapProfile(edge.Curve, Shift);
                edges[j] = boundary.AddSplineEdge(spatial[j], vertices[edge.Start], vertices[edge.End]);
            }
            return (vertices, edges, spatial);
        }
    }

    private static BSplineSurface CreateLinearWall(BSplineCurve profile, Vector3d step, Vector3d direction,
        double length, bool singleStep, double tolerance)
    {
        var surface = BSplineSurface.CreateExtrusion(profile, step, SurfaceParameterAxis.U);
        if (!singleStep)
            return surface;

        if (profile.TryReadOffsetLine(tolerance, out var chord) &&
            chord.TryNormalizeDirection(out var tangent) && Math.Abs(tangent.Dot(direction)) < SolidEffectiveZero)
            return surface;

        var transverseWidth = 1d;
        if (profile.ControlPoints[0].OffsetFrom(profile.ControlPoints[^1]).Length <= tolerance &&
            profile.TryReadOffsetCircle(tolerance, out var circle, out var sweep) &&
            Math.Abs(sweep - Math.Tau) <= tolerance * (Math.PI / 180) &&
            circle.Frame.ZAxis.Cross(direction).Length * length <= tolerance)
            transverseWidth = Math.Tau * circle.Radius;
        return surface.Reparameterize(new(0, 0, length, transverseWidth));
    }
}
