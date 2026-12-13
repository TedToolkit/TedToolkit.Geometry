// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the oblique end cuts in solidcore-ops/tests/blend.rs (#22336).

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool TryRoundPlanarShortRidge(Brep body, BrepEdgeRound selection, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId made)
    {
        result = null;
        made = default;
        token.ThrowIfCancellationRequested();
        if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (6, 12, 8, 6) ||
            !(selection.Radius > tolerance))
            return false;

        try
        {
            var guide = body.GetEdge(selection.Edge);
            if (guide is not
                {
                    StartVertex: { } start, EndVertex: { } end, MassAttribute: null, Tolerance: 0,
                    CurveLabel: null, IsNativeBareLine: null, RayTraversalIsReversed: false,
                } ||
                body.GetVertex(start) is not { Point: var origin, MassAttribute: null, Tolerance: 0 } ||
                body.GetVertex(end) is not { Point: var finish, MassAttribute: null, Tolerance: 0 } ||
                !finish.OffsetFrom(origin).TryGetLengthAndDirection(out var length, out var axis) ||
                !(length > 8 * tolerance) || !TryReadTaperFaces(body, tolerance, out var faces))
                return false;

            var sides = faces.Where(face => face.Uses.Any(use => use.Edge == selection.Edge)).ToArray();
            if (sides is not [var first, var second] ||
                !TryReadPlanarRoundCap(body, faces, first, second, selection.Edge, start, out var near) ||
                !TryReadPlanarRoundCap(body, faces, first, second, selection.Edge, end, out var far) ||
                near.Face.Id == far.Face.Id ||
                !IsObliqueEnd(axis.Dot(near.Face.Inward)) || !IsObliqueEnd(-axis.Dot(far.Face.Inward)) ||
                !(Math.Min(near.FirstEnd.OffsetFrom(origin).Length, near.SecondEnd.OffsetFrom(origin).Length) > length &&
                  Math.Min(far.FirstEnd.OffsetFrom(finish).Length, far.SecondEnd.OffsetFrom(finish).Length) > length) ||
                ReadOpenRoundSide(first, second, near.FirstEnd, near.SecondEnd, origin) != 1 ||
                ReadOpenRoundSide(first, second, far.FirstEnd, far.SecondEnd, finish) != 1)
                return false;

            // Certify the six enclosing support halfspaces before using the cap planes
            // to continue the round to its actual ends.
            if (!IsConvexRidgeStock(body, faces, tolerance, token) ||
                !body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !body.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            for (var i = 0; i < body.Edges.Length; i++)
                if (!HasCertifiedTwoOwnerTrims(body, new(i), tolerance, requireSameClock: true, token))
                    return false;

            if (!TryCompletePlanarOpenBlend(body, selection.Edge, start, end, faces, first, second, near, far, axis,
                    side: 1, size: selection.Radius, chamfer: false, tolerance, preserveShortenedForms: true,
                    clipAuthoredClocks: true, token, out var assembled))
                return false;

            var scale = Math.Max(1, body.Vertices.ToArray().Max(vertex =>
                Math.Max(vertex.Point.MaximumMagnitude, vertex.Point.OffsetFrom(origin).Length)));
            var roundoff = Math.Min(tolerance / 16, scale * CertifiedGeometry.Gamma(256));
            var newVertex = body.Vertices.Length;
            if (!TryCoverTaperedWedgeRoundoff(assembled, [start, end, new(newVertex), new(newVertex + 1)], roundoff, out var covered))
                return false;

            var radial = new BrepEdgeUseReference[]?[assembled.Edges.Length];
            for (var i = 0; i < body.Edges.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                if (i == selection.Edge.Index || body.GetAuthoredRadialUses(i) is not { } original)
                    continue;
                var edited = assembled.GetRadialEdgeUses(new(i)).ToArray();
                radial[i] = Array.ConvertAll(original, use => edited.Single(item =>
                    item.Face == use.Face && item.LoopIndex == use.LoopIndex && item.IsUpper == use.IsUpper));
            }
            var candidate = new Brep(covered, assembled.Edges.ToArray(), assembled.Loops.ToArray(), assembled.Faces.ToArray(),
                assembled.Shells.ToArray(), assembled.Regions.ToArray(), radial, tolerance: body.Tolerance).ReanchorAuthoredRadialUses(token);
            if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
                return false;
            result = candidate;
            made = new(body.Faces.Length);
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static bool IsObliqueEnd(double cosine) => cosine > AngularRoundoff && cosine < 1 - AngularRoundoff;
    }

    private static bool IsConvexRidgeStock(Brep body, PlanarTaperFace[] faces, double tolerance, CancellationToken token)
    {
        foreach (var face in faces)
        {
            token.ThrowIfCancellationRequested();
            if (face.Corners.Length != 4 || face.Corners.Distinct().Count() != 4 || body.GetFace(face.Id) is not
                {
                    SurfaceLabel: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null,
                    ScrewSweepDefinition: null, NativeScrewProvenance: null,
                })
                return false;

            var basePoint = new RoundedVector3d(face.Corners[0]);
            var inward = new RoundedVector3d(face.Inward);
            foreach (var vertex in body.Vertices)
            {
                if (face.Corners.Contains(vertex.Point))
                    continue;
                var signed = (new RoundedVector3d(vertex.Point) - basePoint).Dot(inward);
                if (!(signed.Low > tolerance))
                    return false;
            }
        }
        return true;
    }
}
