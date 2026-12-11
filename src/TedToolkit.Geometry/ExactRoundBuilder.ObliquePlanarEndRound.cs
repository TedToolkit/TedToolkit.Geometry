// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar end sections in blend/fillet_solver/p5/end_sections_fit.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundConvexObliquePlanarEnd(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace)
    {
        rounded = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        var guide = body.GetEdge(selection.Edge);
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (7, 15, 10) ||
            !(selection.Radius > tolerance) || !double.IsFinite(selection.Radius) ||
            guide is not { Curve: LineSegment3d, CurveLabel: null, MassAttribute: null, StartVertex: { } start, EndVertex: { } end } ||
            start == end || body.GetVertex(start) is not { MassAttribute: null, Tolerance: 0 } ||
            body.GetVertex(end) is not { MassAttribute: null, Tolerance: 0 } ||
            body.GetRadialEdgeUses(selection.Edge) is not [var left, var right] || left.Face == right.Face)
            return false;

        try
        {
            if (!TryReadTaperFaces(body, tolerance, out var faces) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;
            var origin = body.GetVertex(start).Point;
            var finish = body.GetVertex(end).Point;
            var first = faces[left.Face.Index];
            var second = faces[right.Face.Index];
            if (!finish.OffsetFrom(origin).TryNormalizeDirection(out var axis) ||
                Math.Abs(first.Inward.Dot(second.Inward)) > AngularRoundoff ||
                !TryReadPlanarRoundCap(body, faces, first, second, selection.Edge, start, out var capStart) ||
                !TryReadPlanarRoundCap(body, faces, first, second, selection.Edge, end, out var capEnd) ||
                capStart.Face.Id == capEnd.Face.Id ||
                ReadOpenRoundSide(first, second, capStart.FirstEnd, capStart.SecondEnd, origin) != 1 ||
                ReadOpenRoundSide(first, second, capEnd.FirstEnd, capEnd.SecondEnd, finish) != 1)
                return false;
            var a = axis.Dot(capStart.Face.Inward);
            var b = -axis.Dot(capEnd.Face.Inward);
            if (Math.Min(a, b) <= AngularRoundoff || Math.Min(a, b) >= 1 - AngularRoundoff ||
                Math.Max(a, b) < 1 - AngularRoundoff)
                return false;

            foreach (var planar in faces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (body.GetFace(planar.Id) is not
                    { SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                        NativeScrewProvenance: null, ScrewSweepDefinition: null } ||
                    planar.Corners.Distinct().Count() != planar.Corners.Length)
                    return false;
                var point = new RoundedVector3d(planar.Corners[0]);
                var inward = new RoundedVector3d(planar.Inward);
                foreach (var vertex in body.Vertices)
                    if (!planar.Corners.Contains(vertex.Point) &&
                        (new RoundedVector3d(vertex.Point) - point).Dot(inward).Low <= tolerance)
                        return false;
            }

            foreach (var id in InnerLPrismEndEdges(capStart, capEnd))
                if (!HasCertifiedTwoOwnerTrims(body, id, tolerance, requireSameClock: true, cancellationToken))
                    return false;
            if (!TryReadPlanarRoundResolution(body, selection, requireTrimProof: true, cancellationToken, out var refusal) ||
                refusal.HasValue || !TryCompletePlanarOpenBlend(body, selection.Edge, start, end, faces, first, second,
                    capStart, capEnd, axis, 1, selection.Radius, chamfer: false, tolerance, preserveShortenedForms: true,
                    clipAuthoredClocks: true, cancellationToken, out var assembled))
                return false;

            // Only the four new contacts can need an arithmetic zone after clipping the original clocks.
            var scale = Math.Max(1, body.Vertices.ToArray().Max(vertex =>
                Math.Max(vertex.Point.MaximumMagnitude, vertex.Point.OffsetFrom(origin).Length)));
            var roundoff = Math.Min(tolerance / 16, scale * CertifiedGeometry.Gamma(256));
            var next = body.Vertices.Length;
            if (!TryCoverTaperedWedgeRoundoff(assembled, [start, end, new(next), new(next + 1)], roundoff, out var covered))
                return false;

            var radial = new BrepEdgeUseReference[]?[assembled.Edges.Length];
            for (var i = 0; i < body.Edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (i == selection.Edge.Index || body.GetAuthoredRadialUses(i) is not { } original)
                    continue;
                var edited = assembled.GetRadialEdgeUses(new(i)).ToArray();
                radial[i] = Array.ConvertAll(original, use => edited.Single(item =>
                    item.Face == use.Face && item.LoopIndex == use.LoopIndex && item.IsUpper == use.IsUpper));
            }

            var candidate = new Brep(covered, assembled.Edges.ToArray(), assembled.Loops.ToArray(), assembled.Faces.ToArray(),
                assembled.Shells.ToArray(), assembled.Regions.ToArray(), radial, tolerance: body.Tolerance)
                .ReanchorAuthoredRadialUses(cancellationToken);
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return false;
            rounded = candidate;
            roundFace = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }
}
