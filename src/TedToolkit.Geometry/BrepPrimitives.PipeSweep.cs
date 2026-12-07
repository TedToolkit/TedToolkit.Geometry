// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmPrimitiveCreation::CreatePipeSweep and its circular-profile placement in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Sweeps a circular section of constant radius along a spline centerline.</summary>
    /// <param name="path">A bounded, continuous spline with regular endpoint tangents. A rotating section requires
    /// continuous tangent directions along the path.</param>
    /// <param name="radius">The positive finite outer radius of the pipe.</param>
    /// <param name="capEnds">Close both ends of an open path with disks.</param>
    /// <param name="translateProfile">Keep the initial circular section orientation as it translates.
    /// False transports the section in the plane perpendicular to the path tangent.</param>
    /// <param name="tolerance">The positive model-space sampling tolerance. Null uses one thousandth of the
    /// path control bounds' half diagonal, as in SMLib.</param>
    /// <returns>The swept B-rep. Uncapped open paths produce a sheet.</returns>
    /// <remarks>The path remains unchanged. A path with coincident ends and matching tangents shares one
    /// section at the seam. Straight and translational sweeps use exact tensor-product geometry.
    /// A translational sweep places a shared circular edge at each change of tangent direction.
    /// A circular centerline with rotating sections uses exact revolution.
    /// For rotating sections the sweep rejects a sampled bend whose radius is at most the pipe radius.
    /// The samples cover each knot span, including its one-sided end limits.</remarks>
    /// <exception cref="ArgumentNullException">The path is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius or tolerance is nonpositive or nonfinite.</exception>
    /// <exception cref="ArgumentException">A required tangent or the path domain is invalid,
    /// or a sampled bend in a rotating sweep reaches the pipe radius.</exception>
    /// <exception cref="ArithmeticException">The section, path frame, or swept geometry cannot be represented.</exception>
    public static Brep CreatePipeSweep(BSplineCurve path, double radius, bool capEnds = true,
        bool translateProfile = false, double? tolerance = null)
    {
        ArgumentNullException.ThrowIfNull(path);
        if (!(radius > 0 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        if (tolerance is { } specified && !(specified > 0 && double.IsFinite(specified)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        var trajectory = path.Extract(new(path.DomainStart, path.DomainEnd));
        var (origin, entering) = trajectory.EvaluateWithDerivative(trajectory.DomainStart);
        var (destination, leaving) = trajectory.EvaluateWithDerivative(trajectory.DomainEnd, SplineKnotSide.Left);
        if (!entering.TryNormalizeDirection(out var tangent) || !leaving.TryNormalizeDirection(out var endTangent) ||
            !Frame3d.TryCreateAxes(tangent, yReference: null, out _, out var transverse, out _))
            throw new ArgumentException("The pipe requires regular endpoint tangents.", nameof(path));
        if (!translateProfile && PipeBendReachesRadius(trajectory, radius))
            throw new ArgumentException("The pipe radius reaches the center of a sampled bend in the path.", nameof(radius));

        var bounds = GetSweepControlBounds(trajectory);
        var halfExtent = bounds.Max.OffsetFrom(default).Scale(.5).Subtract(bounds.Min.OffsetFrom(default).Scale(.5)).Length;
        var fitTolerance = tolerance ?? halfExtent * 1e-3;
        if (!(fitTolerance > 0 && double.IsFinite(fitTolerance)))
            throw new ArithmeticException("The pipe fitting tolerance cannot be represented.");
        var closureTolerance = Math.Min(1e-7, Math.Min(halfExtent, radius) * 1e-6);
        var closed = origin.OffsetFrom(destination).Length <= closureTolerance && tangent.Subtract(endTangent).Length <= 1e-7;

        var frame = MakeFrame(default, tangent, transverse);
        var radial = InitialPipeRadial(frame);
        var localCircle = new Circle3d(MakeFrame(default, radial, radial.Cross(new(1, 0, 0))), radius).ToBSplineCurve();
        BSplineSurface[] walls;
        if (translateProfile)
        {
            var section = MapProfile(localCircle, frame.ToWorld);
            var segments = SplitSweepCurves([trajectory], fitTolerance, normalizeParameters: false);
            walls = Array.ConvertAll(segments, span => BSplineSurface.CreateTranslationalSweep(section, span).SwapUV());
        }
        else
            walls = [CreatePipeWall(trajectory, localCircle, frame, origin, fitTolerance)];

        var boundary = new SolidBoundary();
        var start = walls[0].CreateIsoCurveAtU(walls[0].DomainU.Start);
        var startEdge = boundary.AddRim(start, closed: true);
        var currentEdge = startEdge;
        var previous = start;
        for (var i = 0; i < walls.Length; i++)
        {
            var wall = walls[i];
            var (from, to) = wall.DomainU;
            var final = closed && i == walls.Length - 1;
            if (i > 0 && !SweepSectionsAgree(previous, wall.CreateIsoCurveAtU(from), closureTolerance))
                throw new ArithmeticException("Adjacent pipe sections do not meet.");
            var end = wall.CreateIsoCurveAtU(to);
            if (final && !SweepSectionsAgree(start, end, closureTolerance))
                throw new ArithmeticException("The closed pipe sections do not meet at the seam.");
            var endEdge = final ? startEdge : boundary.AddRim(end, closed: true);
            var startVertex = boundary.Start(currentEdge);
            var endVertex = boundary.Start(endEdge);
            var seam = wall.CreateIsoCurveAtV(wall.DomainV.Start);
            BrepEdgeId? seamEdge = startVertex == endVertex && seam.ControlPoints.IndexOfAnyExcept(seam.ControlPoints[0]) < 0
                ? null : boundary.AddSplineEdge(seam, startVertex, endVertex);
            var vertices = new SweepVertex(startVertex, endVertex, seamEdge, null);
            AddSweptFace(boundary, wall, vertices, vertices, currentEdge, endEdge);
            currentEdge = endEdge;
            previous = end;
        }
        if (capEnds && !closed)
        {
            AddPipeCap(boundary, start, startEdge, origin, tangent.Scale(-1), radius, reverse: false);
            AddPipeCap(boundary, previous, currentEdge, destination, translateProfile ? tangent : endTangent, radius, reverse: true);
        }
        return boundary.BuildSweep();
    }

    // SolidCore's sweep/api_brep.rs::bend_found_within uses this as a refusal test.
    private static bool PipeBendReachesRadius(BSplineCurve path, double radius)
    {
        const int samplesPerSpan = 16;
        var knots = path.Knots;
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        for (var i = path.Degree; i < path.ControlPoints.Length; i++)
        {
            var start = knots[i];
            var end = knots[i + 1];
            if (start == end)
                continue;
            for (var sample = 0; sample <= samplesPerSpan; sample++)
            {
                var t = double.Lerp(start, end, (double)sample / samplesPerSpan);
                var side = t == end ? SplineKnotSide.Left : SplineKnotSide.Right;
                Point3d point;
                try
                {
                    point = path.EvaluateDerivatives(t, derivatives, side);
                }
                catch (ArithmeticException)
                {
                    continue;
                }
                var bend = new CurveDerivatives3d(point, derivatives[0], derivatives[1]);
                if (bend.TryGetCurvatureMagnitude(out var curvature) && curvature * radius >= 1)
                    return true;
            }
        }
        return false;
    }

    private static Vector3d InitialPipeRadial(Frame3d frame)
    {
        var normal = frame.ToLocal(new Vector3d(0, 0, 1));
        if (normal.X < 0)
            normal = normal.Scale(-1);
        var radial = RotateProfileToX(normal).ToWorld(frame.ToLocal(new Vector3d(1, 0, 0)));
        return new(0, radial.Y, radial.Z);
    }

    private static BSplineSurface CreatePipeWall(BSplineCurve trajectory, BSplineCurve section, Frame3d frame,
        Point3d origin, double tolerance)
    {
        var recognitionTolerance = Math.Min(1e-7, tolerance / 1000);
        if (trajectory.TryReadOffsetLine(recognitionTolerance, out _))
            return BSplineSurface.CreateTranslationalSweep(MapProfile(section, frame.ToWorld), trajectory).SwapUV();

        if (trajectory.TryReadOffsetCircle(recognitionTolerance, out var circle, out var angle))
        {
            var initial = MapProfile(section, frame.Translate(origin.OffsetFrom(default)).ToWorld);
            return BSplineSurface.CreateRevolutionSector(initial, circle.Frame, new(0, angle * (180 / Math.PI)));
        }

        return BSplineSurface.CreatePathFrameSweep(section, trajectory, frame.ZAxis, tolerance);
    }

    private static void AddPipeCap(SolidBoundary boundary, BSplineCurve rim, BrepEdgeId edge, Point3d center,
        Vector3d normal, double radius, bool reverse)
    {
        var radial = rim.ControlPoints[0].OffsetFrom(center);
        var cap = MakeFrame(center, radial, normal.Cross(radial));
        var surface = CreatePlane(cap, new(-radius, -radius, radius, radius));
        BrepEdgeUse[] loop = [new(edge, reverse, ProjectCurve(rim, cap))];
        boundary.AddFace(surface, loop);
    }
}
