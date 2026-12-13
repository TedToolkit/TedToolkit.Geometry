// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts placed clearance for the original cylinder and plate trims of a through bore.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PlacedPostFootBoreRim(BrepFaceId Owner, BrepEdgeId Edge, Bounds3d Bounds);

    private sealed record PlacedPostFootBore(Bounds3d Bounds, PlacedPostFootBoreRim First, PlacedPostFootBoreRim Second);

    private bool TryBoundPlacedPostFootBore(BrepFaceId id, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out PlacedPostFootBore? bore)
    {
        bore = null;
        var face = GetFace(id);
        if (face is not { Plane: null, SurfaceLabel: CylinderFaceLabel label, Loops: [var loopId], ProceduralBlend: null,
                ProceduralSweep: null, DraftedSurface: null, NativeScrewProvenance: null, ScrewSweepDefinition: null } ||
            !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)))
            return false;
        var loop = GetLoop(loopId);
        if (loop.TrimCount != 4 || loop.Edges.Length != 4)
            return false;
        var occurrences = loop.Edges.ToArray().GroupBy(use => use.Edge).ToArray();
        if (occurrences.Length != 3 || occurrences.Where(group => group.Count() == 2).ToArray() is not [var seamPair] ||
            occurrences.Where(group => group.Count() == 1).Select(group => group.Key).ToArray() is not [var first, var second] ||
            !ReadRim(first, out var top, out var topVertex) || !ReadRim(second, out var bottom, out var bottomVertex) ||
            top.Owner == bottom.Owner || topVertex == bottomVertex)
            return false;

        var seam = GetEdge(seamPair.Key);
        if (!(seam.StartVertex == topVertex && seam.EndVertex == bottomVertex ||
              seam.StartVertex == bottomVertex && seam.EndVertex == topVertex) ||
            GetRadialEdgeUses(seamPair.Key) is not [var firstSide, var secondSide] ||
            firstSide.Face != id || secondSide.Face != id || firstSide.TrimIndex == secondSide.TrimIndex ||
            firstSide.IsUpper == secondSide.IsUpper || !ReadClock(firstSide, seamPair.Key, out _) ||
            !ReadClock(secondSide, seamPair.Key, out _) || !TryBoundEdgeTrimGap(seamPair.Key, tolerance, out _, token))
            return false;

        // Enclose the entire cylindrical support over its authored active rectangle.
        // It is safe to keep that rectangle when the periodic trim cannot tighten it.
        var support = new BrepFaceSurface3d(face);
        var window = support.Domain;
        if (CertifiedFaceTrims.TryCreate(this, face, cancellationToken: token) is { } trims &&
            trims.TryBoundFaceDomain(window, out var trimmed))
            window = trimmed;
        if (!support.TryGetCertifiedPieceBounds(window, out var bounds))
            return false;
        bore = new(bounds, top, bottom);
        return true;

        bool ReadRim(BrepEdgeId rim, out PlacedPostFootBoreRim result, out BrepVertexId vertex)
        {
            result = default;
            vertex = default;
            token.ThrowIfCancellationRequested();
            var edge = GetEdge(rim);
            if (edge is not { Curve: BSplineCurve { Degree: 2 }, StartVertex: { } point, EndVertex: { } finish } || point != finish ||
                GetRadialEdgeUses(rim) is not [var first, var second] || (first.Face == id) == (second.Face == id))
                return false;
            var planar = first.Face == id ? second : first;
            var cylindrical = first.Face == id ? first : second;
            var owner = GetFace(planar.Face);
            if (planar.LoopIndex == 0 || owner.Plane is not { } plane ||
                GetLoop(owner.Loops[planar.LoopIndex]).TrimCount != 1 ||
                !ReadClock(planar, rim, out var parameters) || !ReadClock(cylindrical, rim, out _) ||
                !TryBoundEdgeTrimGap(rim, tolerance, out _, token) ||
                !TryBoundPlacedPostFootRimCurve(edge.Curve, edge.Interval, null, out var spatial, token) ||
                !TryBoundPlacedPostFootRimCurve(parameters, edge.Interval, plane, out var lifted, token))
                return false;
            result = new(planar.Face, rim, spatial.Union(lifted));
            vertex = point;
            return true;
        }

        bool ReadClock(BrepEdgeUseReference use, BrepEdgeId edge, [NotNullWhen(true)] out ICurve3d? parameters)
        {
            var source = GetFace(use.Face);
            var trim = GetLoop(source.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            parameters = trim.ParameterCurve;
            return trim.Edge == edge && trim.IsReversed == use.IsUpper && parameters is not null &&
                GetEdge(edge).Interval.HasSameBounds(parameters.DomainStart, parameters.DomainEnd);
        }
    }

    private static bool TryBoundPlacedPostFootRimCurve(ICurve3d curve, ParameterInterval active, PlanarSurface3d? plane,
        out Bounds3d bounds, CancellationToken token)
    {
        bounds = default;
        if (!CertifiedCurveSegments.TryReadProfile(curve, active, out var nets))
            return false;
        RoundedVector3d? hull = null;
        foreach (var net in nets)
        {
            token.ThrowIfCancellationRequested();
            foreach (var control in net)
            {
                if (!(control.Weight.Low > 0))
                    return false;
                var point = new RoundedVector3d(control.X, control.Y, control.Z) / control.Weight;
                if (plane is not null)
                    point = new RoundedVector3d(plane.Origin) + new RoundedVector3d(plane.AxisU) * point.X +
                        new RoundedVector3d(plane.AxisV) * point.Y;
                if (!point.IsFinite)
                    return false;
                hull = hull is { } prior ? new(prior.X.Hull(point.X), prior.Y.Hull(point.Y), prior.Z.Hull(point.Z)) : point;
            }
        }
        return hull is { } enclosed && CertifiedSplinePieceBounds.TryMakeBounds(enclosed.X, enclosed.Y, enclosed.Z, out bounds);
    }
}
