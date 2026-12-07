// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts independent wire copies in SolidCore's topology/brep/p6.rs::copy_edges.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Copies selected edges as independent spline wires.</summary>
    /// <param name="edges">Source IDs in the requested output order. Repeated IDs create separate wires.</param>
    /// <param name="destination">The body to append the wires to, or null to create a wire body.</param>
    /// <param name="cancellationToken">Cancels copying and assembly.</param>
    /// <returns>The resulting snapshot and the copied edge IDs in input order.</returns>
    /// <remarks>Each wire uses the copied curve's bounded interval. Both endpoints come from that curve's evaluations,
    /// and endpoints within the destination tolerance share one vertex on the same wire. Edge and vertex mass attributes are copied.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A source edge ID is outside this snapshot.</exception>
    /// <exception cref="InvalidOperationException">An edge lacks endpoints or a positive parameter interval.</exception>
    /// <exception cref="NotSupportedException">An edge has no supported exact spline representation.</exception>
    /// <exception cref="ArithmeticException">The bounded curve or a vertex could not be represented.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (Brep Body, ImmutableArray<BrepEdgeId> Edges) CopyEdges(ReadOnlySpan<BrepEdgeId> edges, Brep? destination = null,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var tolerance = destination?.Tolerance ?? Tolerance;
        if (edges.IsEmpty)
            return (destination ?? CreateEmptyBody(tolerance), []);

        var vertices = new List<BrepVertex>();
        var copies = new BrepEdge[edges.Length];
        var shells = new BrepShell[edges.Length];
        var members = new BrepShellId[edges.Length];
        var ids = ImmutableArray.CreateBuilder<BrepEdgeId>(edges.Length);
        var offset = destination?._edges.Length ?? 0;
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = RequireEdgeForQuery(edges[i]);
            if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || !(edge.Interval.Length > 0))
                throw new InvalidOperationException("A wire copy requires a positive edge interval and both endpoint vertices.");
            var curve = ReadWireCopySpline(edge);
            var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var a = curve.Evaluate(range.Min);
            var b = curve.Evaluate(range.Max, SplineKnotSide.Left);
            var first = new BrepVertexId(vertices.Count);
            var last = first;
            vertices.Add(new(a) { MassAttribute = GetVertex(start).MassAttribute });
            var gap = a.OffsetFrom(b).Length;
            if (a != b && gap >= tolerance)
            {
                last = new(vertices.Count);
                vertices.Add(new(b) { MassAttribute = start == end ? null : GetVertex(end).MassAttribute });
            }
            else if (gap > 0)
            {
                var vertexZone = 2 * gap;
                if (!double.IsFinite(vertexZone))
                    throw new ArithmeticException("The closed wire's endpoint tolerance cannot be represented.");
                vertices[first.Index] = vertices[first.Index] with { Tolerance = vertexZone };
            }
            copies[i] = new(curve, range, first, last) { MassAttribute = edge.MassAttribute };
            shells[i] = new(new(0), [], [new(i)]);
            members[i] = new(i);
            ids.Add(new(checked(offset + i)));
        }

        var wires = new Brep([.. vertices], copies, [], [], shells, [new(true, members)], tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        return (destination is null ? wires : BrepStitcher.Compose([destination, wires], preserveRadialOrder: true), ids.MoveToImmutable());

        BSplineCurve ReadWireCopySpline(BrepEdge edge)
        {
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is { } spline)
                return spline.Reparameterize(edge.Interval);
            return edge.Curve switch
            {
                Circle3d or Ellipse3d or CircularArc3d or EllipticalArc3d => BrepCurveGeometry.ToBoundedSpline(edge, tolerance),
                Hyperbola3d hyperbola => hyperbola.WithDomain(edge.Interval).ToBSplineCurve(),
                _ => throw new NotSupportedException("The selected edge has no supported exact spline representation."),
            };
        }
    }
}
