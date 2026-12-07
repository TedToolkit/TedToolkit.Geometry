// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/trimming_tools.rs::{check_loop,edge_uv_extremes}.

namespace TedToolkit.Geometry;

/// <summary>Identifies how consecutive UV trims meet on their face support.</summary>
[Flags]
public enum BrepLoopTrimGapIssues
{
    /// <summary>The joint satisfies the measured limits.</summary>
    None = 0,
    /// <summary>The lifted endpoints exceed the model-space junction tolerance.</summary>
    SpatialGap = 1,
    /// <summary>The U jump exceeds a tenth of the natural domain without a matching pole or certified bridge.</summary>
    LargeUGap = 2,
    /// <summary>The V jump exceeds a tenth of the natural domain without a matching pole or certified bridge.</summary>
    LargeVGap = 4,
    /// <summary>A large UV jump involves at least one singular endpoint.</summary>
    AtSingularity = 8,
    /// <summary>The endpoint projection or its spatial lift could not be measured.</summary>
    Unmeasured = 16,
}

/// <summary>A report on the joint before a spatial edge in loop traversal order.</summary>
/// <param name="TrimIndex">The trim index after the joint.</param>
/// <param name="Issues">The measured findings.</param>
/// <param name="UvGap">The original UV endpoint representatives and projection status, when available.</param>
/// <param name="SpatialGap">The lifted endpoint separation in model units, when available.</param>
/// <param name="Tolerance">The permitted lifted separation in model units, when available.</param>
public readonly record struct BrepLoopTrimGap(int TrimIndex, BrepLoopTrimGapIssues Issues,
    BrepLoopStartUvGap? UvGap = null, double? SpatialGap = null, double? Tolerance = null);

public sealed partial class Brep
{
    /// <summary>Checks the joints of a face loop's UV trims on their support.</summary>
    /// <param name="faceUse">The face and side that select traversal order.</param>
    /// <param name="loop">The loop belonging to the face.</param>
    /// <param name="cancellationToken">Cancels trim projection and gap checks.</param>
    /// <returns>The joints with a gap, singularity, or unavailable measurement.</returns>
    /// <remarks>Lifted gaps use the same zone rule as spatial loops. Projected endpoints may use the nearest
    /// periodic representative for the UV test. Large jumps away from periodic seams require a bound on
    /// the whole patch or isoparametric segment between the two endpoints.</remarks>
    /// <exception cref="ArgumentException">The loop belongs to another face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepLoopTrimGap[] CheckLoopTrimClosure(BrepFaceUse faceUse, BrepLoopId loop, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var boundary = GetFaceLoop(faceUse, loop);
        if (boundary.Vertex.HasValue)
            return [];
        var face = GetFace(faceUse.Face);
        var support = face.NurbsForm;
        var domain = support.ActiveSurfaceBounds;
        var indices = new List<int>();
        for (var i = 0; i < boundary.TrimCount; i++)
            if (ReadDirectedLoopTrim(boundary, i, faceUse.IsReversed).Edge.HasValue)
                indices.Add(i);
        var reports = new List<BrepLoopTrimGap>();
        bool? closedU = null, closedV = null;
        for (var corner = 0; corner < indices.Count; corner++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var index = indices[corner];
            var prevIndex = indices[corner == 0 ? indices.Count - 1 : corner - 1];
            var current = ReadDirectedLoopTrim(boundary, index, faceUse.IsReversed);
            var previous = ReadDirectedLoopTrim(boundary, prevIndex, faceUse.IsReversed);
            var projectedStart = current.ParameterCurve is null;
            var projectedEnd = previous.ParameterCurve is null;
            try
            {
                if (!TryReadEndpoint(current, index, false, out var start) || !TryReadEndpoint(previous, prevIndex, true, out var end))
                {
                    reports.Add(new(index, BrepLoopTrimGapIssues.Unmeasured));
                    continue;
                }
                if (start.DistanceTo(end) <= 1e-10)
                    continue;
                var startPoint = Lift(start);
                var endPoint = Lift(end);
                var gap = startPoint.OffsetFrom(endPoint).Length;
                if (!double.IsFinite(gap))
                {
                    reports.Add(new(index, BrepLoopTrimGapIssues.Unmeasured));
                    continue;
                }
                var tolerance = ReadLoopJunctionTolerance(previous, GetEdge(previous.Edge!.Value), endPoint,
                    current, GetEdge(current.Edge!.Value), startPoint, gap);
                var issues = gap > tolerance ? BrepLoopTrimGapIssues.SpatialGap : BrepLoopTrimGapIssues.None;
                var u = LargeJump(start.X, end.X, domain.U, SurfaceParameterAxis.U, ref closedU);
                var v = LargeJump(start.Y, end.Y, domain.V, SurfaceParameterAxis.V, ref closedV);
                if (u || v)
                {
                    var singularStart = Singularity(start);
                    var singularEnd = Singularity(end);
                    var shared = singularStart & singularEnd;
                    var wrongU = u && (shared & SurfaceSingularDirections.U) == 0;
                    var wrongV = v && (shared & SurfaceSingularDirections.V) == 0;
                    var clears = (wrongU || wrongV) && gap <= tolerance &&
                        !(wrongU && (closedU ??= IsClosed(SurfaceParameterAxis.U))) &&
                        !(wrongV && (closedV ??= IsClosed(SurfaceParameterAxis.V))) &&
                        TryClearGap(start, end, startPoint, endPoint, tolerance);
                    if (!clears)
                    {
                        if (wrongU)
                            issues |= BrepLoopTrimGapIssues.LargeUGap;
                        if (wrongV)
                            issues |= BrepLoopTrimGapIssues.LargeVGap;
                        if ((singularStart | singularEnd) != SurfaceSingularDirections.None)
                            issues |= BrepLoopTrimGapIssues.AtSingularity;
                    }
                }
                if (issues != BrepLoopTrimGapIssues.None)
                    reports.Add(new(index, issues, new(start, end, projectedStart || projectedEnd), gap, tolerance));
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException or ArgumentOutOfRangeException)
            {
                reports.Add(new(index, BrepLoopTrimGapIssues.Unmeasured));
            }

            bool LargeJump(double a, double b, ParameterInterval interval, SurfaceParameterAxis axis, ref bool? closed)
            {
                var limit = .1 * interval.Length;
                if (!(Math.Abs(a - b) > limit))
                    return false;
                if (!(projectedStart || projectedEnd) || !(closed ??= IsClosed(axis)))
                    return true;
                var turns = Math.Round((b - a) / interval.Length, MidpointRounding.AwayFromZero);
                var lifted = a + turns * interval.Length;
                return !double.IsFinite(lifted) || Math.Abs(lifted - b) > limit;
            }
        }
        return reports.ToArray();

        bool TryReadEndpoint(BrepTrim trim, int index, bool atEnd, out Point2d point)
        {
            if (trim.ParameterCurve is not null)
            {
                point = EvaluateParameterTrim(trim, atEnd ? 1 : 0);
                return true;
            }
            var projected = TryProjectFaceVertexUse(face, boundary, faceUse.IsReversed != atEnd,
                atEnd ? boundary.TrimCount - 1 - index : index, out var sample, cancellationToken);
            point = sample.Parameters;
            return projected;
        }

        Point3d Lift(Point2d p) => face.ProceduralBlend?.Evaluate(p.X, p.Y) ?? face.ProceduralSweep?.Evaluate(p.X, p.Y) ??
            face.Plane?.Evaluate(p.X, p.Y) ?? support.Evaluate(p.X, p.Y);

        bool IsClosed(SurfaceParameterAxis axis) => face.Plane is null && support.IsClosed(axis, distanceTolerance: Tolerance);

        SurfaceSingularDirections Singularity(Point2d p) => face.Plane is null
            ? support.ClassifySingularity(p.X, p.Y, Tolerance)
            : SurfaceSingularDirections.None;

        bool TryClearGap(Point2d start, Point2d end, Point3d a, Point3d b, double tolerance)
        {
            var rectangle = Bounds2d.Empty.Include(start).Include(end);
            return domain.Contains(start) && domain.Contains(end) &&
                face.ProceduralBlend is null && face.ProceduralSweep is null &&
                SurfaceCertification.ClearsLoopGap(support, rectangle, a, b, tolerance);
        }
    }
}
