// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts oriented face-loop extraction in topology/face/p2.rs::create_curves_from_face.

namespace TedToolkit.Geometry;

/// <summary>Selects the curve representations to read from a face boundary.</summary>
[Flags]
public enum BrepFaceBoundaryCurveMode
{
    /// <summary>Reads the model-space edge curves and their active intervals.</summary>
    Spatial = 1,
    /// <summary>Reads UV trim curves and adds lines across gaps larger than one percent of the UV domain diagonal.</summary>
    Parameter = 2,
    /// <summary>Reads the spatial and UV representations of each modeled boundary use.</summary>
    Both = Spatial | Parameter
}

/// <summary>A directed curve occurrence in the boundary of a face.</summary>
/// <param name="Edge">The edge whose active range the occurrence uses, if any.</param>
/// <param name="SingularVertex">The vertex of an authored UV span that collapses to a model-space point.</param>
/// <param name="IsReversed">Whether traversal uses the decreasing parameters of the supplied curves.</param>
/// <param name="Spatial">The spatial curve and its active edge interval when requested and present.</param>
/// <param name="Parameters">The UV curve over its authored or recovered parameter range when requested.</param>
public readonly record struct BrepFaceBoundaryCurve(BrepEdgeId? Edge, BrepVertexId? SingularVertex, bool IsReversed,
    SurfaceBoundaryEdge? Spatial, ICurve2d? Parameters)
{
    /// <summary>Gets whether this line was added to join distinct UV endpoints in a parameter-only extraction.</summary>
    public bool IsGapConnector => Edge is null && SingularVertex is null && Parameters is not null;
}

/// <summary>The directed curve occurrences of one loop, or the point associated with a vertex loop.</summary>
public sealed class BrepFaceBoundaryLoop
{
    private readonly BrepFaceBoundaryCurve[] _curves;

    internal BrepFaceBoundaryLoop(BrepLoopId id, BrepFaceBoundaryCurve[] curves, BrepVertexId? vertex = null,
        Point3d? vertexPoint = null)
    {
        Id = id;
        _curves = curves;
        Vertex = vertex;
        VertexPoint = vertexPoint;
    }

    /// <summary>Gets the source loop ID in the snapshot.</summary>
    public BrepLoopId Id { get; }

    /// <summary>Gets the model-space vertex ID for a point loop.</summary>
    public BrepVertexId? Vertex { get; }

    /// <summary>Gets the position for a point loop.</summary>
    public Point3d? VertexPoint { get; }

    /// <summary>Gets the curve occurrences in traversal order.</summary>
    public ReadOnlySpan<BrepFaceBoundaryCurve> Curves => _curves;
}

public sealed partial class Brep
{
    /// <summary>Extracts the boundary curves and point loops of an oriented face.</summary>
    /// <param name="faceUse">The face and the side determining traversal.</param>
    /// <param name="mode">The spatial or UV representations to include.</param>
    /// <param name="cancellationToken">Cancels traversal and UV recovery.</param>
    /// <returns>The boundaries in face loop order, with the exterior loop first when present.</returns>
    /// <remarks>Spatial curves retain their original edge intervals and UV curves retain their own parameters.
    /// Each occurrence reports traversal separately. Parameter output includes authored singular trims. In parameter-only
    /// mode, added gap connectors are identified separately from modeled edge and vertex uses.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or mode is invalid.</exception>
    /// <exception cref="ArithmeticException">A requested UV curve cannot be recovered.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepFaceBoundaryLoop[] GetFaceBoundaryCurves(BrepFaceUse faceUse,
        BrepFaceBoundaryCurveMode mode = BrepFaceBoundaryCurveMode.Both, CancellationToken cancellationToken = default)
    {
        if (mode is not (BrepFaceBoundaryCurveMode.Spatial or BrepFaceBoundaryCurveMode.Parameter or BrepFaceBoundaryCurveMode.Both))
            throw new ArgumentOutOfRangeException(nameof(mode));
        var face = RequireFaceForQuery(faceUse.Face);
        cancellationToken.ThrowIfCancellationRequested();
        var wantParameters = (mode & BrepFaceBoundaryCurveMode.Parameter) != 0;
        var wantSpatial = (mode & BrepFaceBoundaryCurveMode.Spatial) != 0;
        var domain = face.Surface.ActiveSurfaceBounds;
        var gapThreshold = double.Hypot(domain.Width, domain.Height) / 100;
        var result = new BrepFaceBoundaryLoop[face.Loops.Length];
        for (var i = 0; i < result.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = face.Loops[i];
            var loop = GetLoop(id);
            if (loop.Vertex is { } vertex)
            {
                result[i] = new(id, [], vertex, GetVertex(vertex).Point);
                continue;
            }

            var curves = new List<BrepFaceBoundaryCurve>(loop.TrimCount);
            for (var j = 0; j < loop.TrimCount; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = ReadDirectedLoopTrim(loop, j, faceUse.IsReversed);
                if (trim.Edge is null && !wantParameters)
                    continue;
                var edge = trim.Edge is { } edgeId ? GetEdge(edgeId) : (BrepEdge?)null;
                SurfaceBoundaryEdge? spatial = edge is { } item ? new(item.Curve, item.Interval, trim.IsReversed) : null;
                var uv = wantParameters ? ReadBoundaryParameters(trim, spatial, edge?.Tolerance ?? 0) : null;
                curves.Add(new(trim.Edge, trim.SingularVertex, trim.IsReversed, wantSpatial ? spatial : null, uv));
            }

            var ordered = mode == BrepFaceBoundaryCurveMode.Parameter
                ? CloseBoundaryParameterGaps(curves, gapThreshold, cancellationToken) : curves.ToArray();
            result[i] = new(id, ordered);
        }
        return result;

        ICurve2d ReadBoundaryParameters(BrepTrim trim, SurfaceBoundaryEdge? edge, double edgeTolerance)
        {
            if (trim.UvCurve is { } typed)
                return typed;
            if (trim.ParameterCurve is { } embedded)
                return new BoundedUvCurve(embedded, new(embedded.DomainStart, embedded.DomainEnd));
            if (edge is { } spatial && SurfaceParameterCurves.TryRecoverFittedEdge(face.Surface, spatial,
                    out var recovered, Math.Max(1e-12, Math.Max(Tolerance, edgeTolerance)), domain))
            {
                cancellationToken.ThrowIfCancellationRequested();
                return recovered;
            }
            throw new ArithmeticException("The face boundary has no recoverable parameter curve.");
        }
    }

    private static BrepFaceBoundaryCurve[] CloseBoundaryParameterGaps(List<BrepFaceBoundaryCurve> curves, double threshold,
        CancellationToken cancellationToken)
    {
        if (curves.Count == 0)
            return [];
        var closed = new List<BrepFaceBoundaryCurve>(curves.Count);
        var previous = EvaluateBoundaryParameterEnd(curves[^1], atStart: false);
        foreach (var curve in curves)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = EvaluateBoundaryParameterEnd(curve, atStart: true);
            if (next.OffsetFrom(previous).Length > threshold)
                closed.Add(new(null, null, false, null, new BSplineCurve2d(1, [previous, next], [0, 0, 1, 1])));
            closed.Add(curve);
            previous = EvaluateBoundaryParameterEnd(curve, atStart: false);
        }
        return closed.ToArray();
    }

    private static Point2d EvaluateBoundaryParameterEnd(BrepFaceBoundaryCurve boundary, bool atStart)
    {
        var curve = boundary.Parameters!;
        return atStart != boundary.IsReversed ? curve.Evaluate(curve.DomainStart, SplineKnotSide.Right) :
            curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
    }
}
