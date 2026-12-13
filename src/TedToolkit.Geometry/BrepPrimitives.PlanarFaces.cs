// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_planar_faces_with_3d_curves_and_edges in topology/brep/p8.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Creates the planar sheet faces bounded by a collection of coplanar spatial curves.</summary>
    /// <param name="curves">Bounded curves forming one or more closed loops, in arbitrary order and orientation.</param>
    /// <param name="modelTolerance">The positive finite model distance for planarity and endpoint joins.</param>
    /// <param name="cancellationToken">Cancels curve preparation and face construction.</param>
    /// <returns>One face for each material outline, with its immediate holes.</returns>
    /// <remarks>Nested islands form separate faces. The result has affine plane supports and retains the bounded
    /// spline geometry of the edges. Joins within tolerance can share one endpoint.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The model tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The curves cannot bound closed regions of a common plane.</exception>
    /// <exception cref="ArithmeticException">The curves or faces cannot be represented at the available precision.</exception>
    public static Brep CreatePlanarFaces(ReadOnlySpan<ICurve3d> curves, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default) => BuildPlanarFaces(curves, modelTolerance, cancellationToken, out _);

    /// <summary>Creates planar sheet faces and identifies the input curve that produced each edge.</summary>
    /// <param name="curves">Bounded curves forming one or more closed loops, in arbitrary order and orientation.</param>
    /// <param name="modelTolerance">The positive finite model distance for planarity and endpoint joins.</param>
    /// <param name="cancellationToken">Cancels curve preparation and face construction.</param>
    /// <returns>The planar body and mappings in boundary construction order. Each edge ID indexes that body.
    /// Each curve index is zero-based in <paramref name="curves"/>.</returns>
    /// <remarks>Curve indices retain their input meaning when loop construction reorders or reverses the curves.</remarks>
    /// <inheritdoc cref="CreatePlanarFaces" path="/exception"/>
    /// <exception cref="OperationCanceledException">Construction was canceled.</exception>
    public static (Brep Body, (BrepEdgeId Edge, int CurveIndex)[] Edges) CreatePlanarFacesWithEdges(
        ReadOnlySpan<ICurve3d> curves, double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        var order = new List<int>();
        var body = BuildPlanarFaces(curves, modelTolerance, cancellationToken, out var edges, order);
        var sources = new (BrepEdgeId Edge, int CurveIndex)[edges.Length];
        for (var index = 0; index < edges.Length; index++)
            sources[index] = (edges[index], order[index]);
        return (body, sources);
    }

    private static Brep BuildPlanarFaces(ReadOnlySpan<ICurve3d> curves, double modelTolerance, CancellationToken cancellationToken,
        out BrepEdgeId[] edges, List<int>? curveOrder = null)
    {
        if (!(modelTolerance > 0 && double.IsFinite(1000 * modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        if (curves.IsEmpty)
            throw new ArgumentException("At least one bounded planar curve is required.", nameof(curves));
        var splines = new BSplineCurve[curves.Length];
        for (var i = 0; i < splines.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            splines[i] = ReadSweepSpline(curves[i], modelTolerance, nameof(curves));
        }

        var profile = BuildSweepProfile(splines, modelTolerance, static _ => default, curveOrder: curveOrder);
        if (profile.CapFrame is not { } frame)
            throw new ArgumentException("The curves must form closed, nonintersecting loops on a common plane.", nameof(curves));

        var boundary = new SolidBoundary(modelTolerance);
        var vertices = Array.ConvertAll(profile.Vertices, point => boundary.AddVertex(point));
        edges = new BrepEdgeId[profile.Edges.Length];
        var first = 0;
        foreach (var count in profile.LoopSizes)
        {
            for (var i = 0; i < count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var index = first + i;
                var edge = profile.Edges[index];
                if (edge.End != profile.Edges[first + (i + 1) % count].Start)
                    throw new ArgumentException("The planar boundary has a gap beyond the endpoint tolerance.", nameof(curves));
                foreach (var point in edge.Curve.ControlPoints)
                    if (Math.Abs(point.OffsetFrom(frame.Origin).Dot(frame.ZAxis)) > modelTolerance)
                        throw new ArgumentException("A boundary curve exceeds the plane tolerance.", nameof(curves));
                edges[index] = boundary.AddSplineEdge(edge.Curve, vertices[edge.Start], vertices[edge.End]);
            }
            first += count;
        }
        AddProfileCaps(boundary, profile, frame, edges, reverse: false, analytic: true);
        return boundary.BuildSweep();
    }
}
