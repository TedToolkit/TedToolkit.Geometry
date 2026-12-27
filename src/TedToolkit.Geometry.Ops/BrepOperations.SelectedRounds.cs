// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constant-round dispatch order in solidcore-ops/src/blend.rs::blend_impl_in.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Tries to apply constant-radius rounds to selected edges of a portable solid or supported open sheet.</summary>
    /// <param name="body">The input B-rep record, which the operation leaves intact.</param>
    /// <param name="rounds">Distinct input edge IDs in application order, each with a finite radius greater than 1e-12 model units.</param>
    /// <param name="rounded">The result with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <param name="roundFaces">The round and corner face IDs in result record order, including replacement boundary faces
    /// from a mixed cusp rollover, or an empty array on refusal.</param>
    /// <param name="cancellationToken">Checks for cancellation before construction, during run-out construction, and before returning a result.</param>
    /// <returns>True when the entire selection was rounded. An empty, repeated, or unsupported selection returns false.</returns>
    /// <remarks>Ordinary construction on a sharp rectangular solid covers one bare line edge, two to four parallel bare line edges,
    /// three bare line edges at one corner with a common radius, or all twelve edges with a common radius.
    /// A pair of vertical edges can replace a certified rectangular end
    /// with a semicylinder when the radius equals half its width. A complete cap rim on a rectangular solid with four equal vertical
    /// rounds can take one larger convex round where it fits. The complete floor chain of a front-open or closed rectangular
    /// pocket with equal vertical corner rounds can take one larger concave round where it fits. The pocket branches rebuild
    /// straight edges on canonical lines and preserve eligible roof circle labels with their authored sense and unit parameter
    /// interval. One axial knife edge of a uniform rectangular prism with a concave quarter-cylinder wall can take a round
    /// whose two contacts fit on its existing supports. A single axial guide can also carry a round whose cylindrical
    /// contact crosses one whole axial seam between sectors of the same circular support. A closed circular rim can
    /// round over a retained cylindrical or conical wall, or consume the full wall of a coaxial capped cylinder.
    /// The concave axial edge of a two-cylinder prism with square end caps can take a round where both rails fit.
    /// One circular boss rim or through-hole rim can round on a solid whose other faces are affine planes.
    /// A radius equal to the cylindrical radius can replace a supported end cap with a hemisphere. A circular end of a bent tube
    /// with one periodic spline wall and two planar caps can take a round where both rail lifts fit. A closed cubic rim
    /// with a sharp turn can join its rolling faces along a mitre and retain the adjacent wall seam. Both rims on one
    /// end of a coaxial tube can take independently fitting rounds. A convex straight edge of a six-face planar solid can take
    /// a round ending on its own square planar caps. A convex upright of a supported beveled prism can round into
    /// its original perpendicular and oblique caps. A planar guide can also end on a proved single tangent branch
    /// of an adjoining cylindrical round. The reflex edge of a certified orthogonal L prism can take a round
    /// ending on its two planar caps. The convex outer edge can take a concentric round when the retained inner
    /// bend and both caps clear the cut. A convex axial edge between a plane and a circular cylinder can take a
    /// round with planar ends when both contacts fit. A single straight round can also consume one wall of a
    /// certified rectangular solid when its other rail remains inside the retained support. Two adjoining concave
    /// circular boss-root edges can take equal-radius rounds with one shared section and transverse planar ends.
    /// A supported planar ledge can round along its straight convex intersection with a cylindrical bore.
    /// An adjoining concave guide of the same radius can continue that round across the tangent bore seam.
    /// The four root edges of a rectangular boss can take equal concave rounds that meet at swept horn-torus corners.
    /// A convex outer edge can round on a planar block while retaining a circular boss or blind hole clear of the band.
    /// The same round can retain a complete upright circular boss or deep blind hole whose footprint is inside the band.
    /// A straight round that covers an upright rectangular boss or deep rectangular blind pocket continues all four walls to its band.
    /// It can also retain one of each when their footprints are separated along the guide.
    /// The five inner rim edges of a symmetric straight U-channel can take one radius across
    /// upright lines and circular bends within a quarter degree of tangency when both rolls fit.
    /// A flat-capped sphere can round its
    /// complete two-arc rim at one radius while retaining the sphere meridian. An exterior roof edge over a rectangular
    /// through-opening can take a convex round past the opposite rim if the remaining bridge clears the opening.
    /// The operation also tries independent
    /// convex run-outs on the original body. A qualifying tangential mixed cusp rounds the convex edge first and then the
    /// remaining concave chain, using the radius assigned to each original edge. A sheet with two orthogonal axis-aligned planar walls can round their shared
    /// ruling where both rails fit. A sharp edge between supported mirrored spline faces can round from a tangential run-out to its neighboring spline faces.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID or radius is outside its documented range.</exception>
    /// <exception cref="ArgumentException">The input record fails geometry or topology validation.</exception>
    /// <exception cref="ArithmeticException">The input geometry or planning queries exceed supported coordinate precision.</exception>
    /// <exception cref="NotSupportedException">The input record contains an unsupported representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRoundSelectedEdges(BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out BrepRecord? rounded, out ImmutableArray<BrepFaceId> roundFaces,
        CancellationToken cancellationToken = default) =>
        TryRoundSelectedEdges(body, rounds, out rounded, out roundFaces, out _, cancellationToken);

    /// <summary>Tries to round the selected edges and reports a proved resolution refusal.</summary>
    /// <param name="body">The input B-rep record, which the operation leaves intact.</param>
    /// <param name="rounds">Distinct input edge IDs and their finite radii greater than 1e-12 model units, in application order.</param>
    /// <param name="rounded">The result with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <inheritdoc cref="TryRoundSelectedEdges(BrepRecord, ReadOnlySpan{BrepEdgeRound}, out BrepRecord, out ImmutableArray{BrepFaceId}, CancellationToken)" path="/param[@name='roundFaces']"/>
    /// <param name="refusal">The first proved too-small round in selection order. This is <see langword="null"/> on success or another refusal.</param>
    /// <param name="cancellationToken">Checks for cancellation before processing, during supported proof work, and before returning a result or certified refusal.</param>
    /// <returns>True when the entire selection was rounded.</returns>
    /// <remarks>The diagnostic requires a supported rectangular or planar-ended selection with both stored trims of the refused edge certified within its effective tolerance.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID or radius is outside its documented range.</exception>
    /// <exception cref="ArgumentException">The input record fails geometry or topology validation.</exception>
    /// <exception cref="ArithmeticException">The input geometry or planning queries exceed supported coordinate precision.</exception>
    /// <exception cref="NotSupportedException">The input record contains an unsupported representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRoundSelectedEdges(BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out BrepRecord? rounded, out ImmutableArray<BrepFaceId> roundFaces, out BrepRoundTooSmallRefusal? refusal,
        CancellationToken cancellationToken = default) =>
        TryRoundSelectedEdgesCore(body, rounds, out rounded, out roundFaces, out refusal, out _, out _, out _, cancellationToken);

    /// <summary>Tries to round the selected edges and reports a proved reason for refusal.</summary>
    /// <param name="body">The input B-rep record, which the operation leaves intact.</param>
    /// <param name="rounds">Distinct input edge IDs in application order, each with a finite radius greater than 1e-12 model units.</param>
    /// <param name="rounded">The result with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <inheritdoc cref="TryRoundSelectedEdges(BrepRecord, ReadOnlySpan{BrepEdgeRound}, out BrepRecord, out ImmutableArray{BrepFaceId}, CancellationToken)" path="/param[@name='roundFaces']"/>
    /// <param name="refusal">The first proved resolution refusal in selection order or a proved smooth-seam or lamina refusal
    /// for a single edge, overlap of equal-radius bands, a box corner taking the whole of an edge, a pocket wall limit,
    /// a round that lies past an end of an edge shared by a cylinder and a spherical pocket, breakthrough into a rectangular hollow,
    /// a round that would take all the material above a rectangular opening, separate round ends beyond their opening rims,
    /// or the side-edge radius limit for a circular round on a D-shaped prism.
    /// This is <see langword="null"/> on success or when no supported reason is proved.</param>
    /// <param name="cancellationToken">Checks for cancellation before processing, during supported proof work, and before publishing a result or refusal.</param>
    /// <returns>True when the entire selection was rounded.</returns>
    /// <remarks>The smooth-seam diagnostic covers a single straight axial edge of a closed six-face solid, where a plane
    /// and a circular cylinder continue each other. It requires both held affine trims on the full edge clock.
    /// The lamina diagnostic requires exactly one face occurrence of the edge. Equal-radius rounds on opposing edges
    /// of a proved rectangular face may report the radius at first band contact. Three equal-radius rounds meeting at one
    /// axis-aligned box corner may report the first exhausted edge in selection order and its retry radius, using the
    /// stored edge tolerance to bound the fit. A complete concave floor selection
    /// of a proved closed rectangular pocket with rounded corners may report its wall height.
    /// A single concave round on a proved orthogonal L-prism may identify the support where its rail exceeds the available width.
    /// For a certified quarter-cylinder meeting a spherical pocket, a single round may report an end beyond which every rolling-ball center falls.
    /// The retry radius certifies a local section inside that end. A single horizontal convex roof edge of an axis-aligned box
    /// with a bottom-open rectangular hollow can carry a circular round that clears the hollow, or report a positive retry radius
    /// when the requested round would cut through it. A round on a proved rectangular bridge may report a positive
    /// retry radius when it would split the material on either side of the opening. A pair of separate round ends at
    /// a through opening may report the exact radius that consumes both rims and still closes in the source solid.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID or radius is outside its documented range.</exception>
    /// <exception cref="ArgumentException">The input record fails geometry or topology validation.</exception>
    /// <exception cref="ArithmeticException">The input geometry or planning queries exceed supported coordinate precision.</exception>
    /// <exception cref="NotSupportedException">The input record contains an unsupported representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryRoundSelectedEdgesWithRefusal(BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out BrepRecord? rounded, out ImmutableArray<BrepFaceId> roundFaces, out BrepSelectedRoundRefusal? refusal,
        CancellationToken cancellationToken = default)
    {
        refusal = null;
        if (TryRoundSelectedEdgesCore(body, rounds, out rounded, out roundFaces, out var resolution, out var source,
                out var innerPrismSource, out var geometry, cancellationToken))
            return true;

        cancellationToken.ThrowIfCancellationRequested();
        BrepSelectedRoundRefusal? detail = resolution is { } tooSmall ? new BrepSelectedRoundRefusal.RoundTooSmall(tooSmall) : geometry;
        if (detail is null && rounds.Length == 1)
        {
            var edge = rounds[0].Edge;
            // The failed run-out fallback has already validated the face loops and any supplied radial lists.
            if (HasSingleRoundEdgeOccurrence(body, edge.Index, cancellationToken))
                detail = new BrepSelectedRoundRefusal.NotBlendable(edge, BrepSelectedRoundUnblendableReason.NotTwoFaces);
            else if (source is not null && ProvesSmoothSelectedRoundRefusal(source, edge, cancellationToken))
                detail = new BrepSelectedRoundRefusal.NotBlendable(edge, BrepSelectedRoundUnblendableReason.Smooth);
        }
        if (detail is null && source is not null &&
            ExactRoundBuilder.TryReadSelectedBoxBandOverlap(source, rounds, cancellationToken, out var contact))
        {
            detail = new BrepSelectedRoundRefusal.BandsOverlap(rounds[0].Edge, rounds[1].Edge, contact.Face,
                new(contact.EdgeMidpoint.X, contact.EdgeMidpoint.Y, contact.EdgeMidpoint.Z),
                new(contact.FacePoint.X, contact.FacePoint.Y, contact.FacePoint.Z), contact.ContactRadius);
        }
        if (detail is null && source is not null &&
            ExactRoundBuilder.TryReadSelectedBoxCornerFit(source, rounds, cancellationToken, out var fit))
        {
            detail = new BrepSelectedRoundRefusal.CornersTakeWholeEdge(fit.Edge,
                new(fit.EdgeMidpoint.X, fit.EdgeMidpoint.Y, fit.EdgeMidpoint.Z), fit.FitRadius);
        }
        if (detail is null && innerPrismSource is not null && rounds is [var inner] &&
            ExactRoundBuilder.TryReadInnerLPrismRailLimit(innerPrismSource, inner, 1e-8, cancellationToken, out var rail))
        {
            detail = new BrepSelectedRoundRefusal.ConcavePrismRailLeavesFace(inner.Edge, rail.Support,
                new(rail.Midpoint.X, rail.Midpoint.Y, rail.Midpoint.Z), rail.ContactRadius);
        }
        if (detail is null && rounds.Length == 8 && (body.Faces.Length, body.Edges.Length, body.Vertices.Length) == (15, 36, 24))
        {
            var pocket = source ?? BrepConverter.ToKernel(body, validateTopology: true);
            if (pocket.TryReadClosedPocketWallLimit(rounds, 1e-8, cancellationToken, out var limit))
                detail = new BrepSelectedRoundRefusal.RailLeavesFace(limit.Floor, limit.Wall, limit.Opening, limit.Height);
        }
        if (detail is null && rounds is [var past] &&
            body.Faces.Any(face => face is { SurfaceLabel: CylinderSurfaceRecord }) &&
            body.Faces.Any(face => face is { SurfaceLabel: SphereSurfaceRecord }))
        {
            var stock = source ?? BrepConverter.ToKernel(body, validateTopology: true);
            if (ExactRoundBuilder.TryReadPastCylinderRoundEnd(stock, past, cancellationToken, out var limit))
                detail = new BrepSelectedRoundRefusal.BallPastEnd(past.Edge, new(limit.End.X, limit.End.Y, limit.End.Z),
                    limit.FitRadius, limit.OffsetCollapses);
        }
        detail ??= TryReadPostFootRoundBelowResolution(body, rounds, cancellationToken);
        detail ??= TryReadPostFootSeparateEndFit(body, rounds, cancellationToken);
        if (detail is null && rounds is [var arcRound])
            detail = TryReadDPrismArcEndLimit(body, source, arcRound, cancellationToken);
        if (detail is null && rounds is [var shaftRound])
            detail = TryReadOpenShaftFitRefusal(body, source, shaftRound, cancellationToken);
        if (detail is null && rounds is [var kept] && body.Faces.Length == 8 &&
            body.Faces.Any(face => face.SurfaceLabel is ConeSurfaceRecord))
        {
            var stock = source ?? BrepConverter.ToKernel(body, validateTopology: true);
            if (stock.TryReadTiltedBossUnderStraightRound(kept, cancellationToken, out var support, out var wall))
                detail = new BrepSelectedRoundRefusal.WallsNotUpright(kept.Edge, support, wall);
        }
        cancellationToken.ThrowIfCancellationRequested();
        refusal = detail;
        return false;
    }

    private static bool HasSingleRoundEdgeOccurrence(BrepRecord body, int edge, CancellationToken cancellationToken)
    {
        if (body.Edges[edge].Uses is { } uses)
            return uses.Length == 1;

        var found = false;
        foreach (var face in body.Faces)
        foreach (var loop in face.Loops)
        foreach (var trim in body.Loops[loop].Trims)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (trim.Edge != edge)
                continue;
            if (found)
                return false;
            found = true;
        }
        return found;
    }

    private static bool TryRoundSelectedEdgesCore(BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out BrepRecord? rounded, out ImmutableArray<BrepFaceId> roundFaces, out BrepRoundTooSmallRefusal? refusal,
        out Brep? ordinarySource, out Brep? innerPrismSource, out BrepSelectedRoundRefusal? geometryRefusal,
        CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        cancellationToken.ThrowIfCancellationRequested();
        rounded = null;
        roundFaces = [];
        refusal = null;
        ordinarySource = null;
        innerPrismSource = null;
        geometryRefusal = null;
        if (rounds.IsEmpty)
            return false;
        if (body.Edges.IsDefault)
            throw new ArgumentException("The input record requires an edge table.", nameof(body));

        var distinct = new HashSet<BrepEdgeId>();
        var edges = new BrepEdgeId[rounds.Length];
        var radii = new double[rounds.Length];
        for (var i = 0; i < rounds.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (edge, radius) = rounds[i];
            if ((uint)edge.Index >= (uint)body.Edges.Length || !(radius > 1e-12 && double.IsFinite(radius)))
                throw new ArgumentOutOfRangeException(nameof(rounds));
            distinct.Add(edge);
            edges[i] = edge;
            radii[i] = radius;
        }
        if (distinct.Count != rounds.Length)
            return false;

        var ordinary = TryRoundOrdinaryBoxSelection(body, rounds, cancellationToken, out var resolutionRefusal, out ordinarySource);
        if (resolutionRefusal.HasValue)
        {
            cancellationToken.ThrowIfCancellationRequested();
            refusal = resolutionRefusal;
            return false;
        }

        ordinary ??=
            TryRoundTightBoxSelection(body, rounds, cancellationToken) ?? TryRoundTightPocketSelection(body, rounds, cancellationToken) ??
            TryRoundSweptBossRootSelection(body, rounds, cancellationToken) ??
            TryRoundAxialKnifeSelection(body, rounds, cancellationToken) ??
            TryRoundSingleCurvedPrismSelection(body, rounds, cancellationToken) ??
            TryRoundTwoCylinderAxialSelection(body, rounds, cancellationToken) ??
            TryRoundConvexBoreLedgeSelection(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundNotchedBoxOutlineSelection(body, rounds, cancellationToken) ??
            TryRoundChannelRimSelection(body, rounds, cancellationToken) ??
            TryRoundConsumedPlatePairSelection(body, rounds, cancellationToken) ??
            TryRoundConsumedPlanarWallThroughBoresSelection(body, rounds, cancellationToken) ??
            TryRoundConsumedCylinderWallSelection(body, rounds, cancellationToken) ??
            TryRoundConsumedDiscWallSelection(body, rounds, cancellationToken) ??
            TryRoundRetainedRevolvedWallSelection(body, rounds, cancellationToken) ??
            TryRoundRetainedConicalRimSelection(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundCrossBoreRim(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundRimWithKeptBoss(body, ordinarySource, rounds, cancellationToken, out geometryRefusal) ??
            TryRoundBoxWithKeptConicalBoss(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundIndependentFeatureChains(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundEdgeWithClearCircularFeature(body, rounds, cancellationToken) ??
            TryRoundThroughUprightCircularFeature(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundThroughRectangularFeature(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundBentTubeRimSelection(body, rounds, cancellationToken) ??
            TryRoundClosedRimSelection(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundPairedTubeRimSelection(body, rounds, cancellationToken) ??
            TryRoundUprightWindowSelection(body, ordinarySource, rounds, cancellationToken) ??
            TryRoundConicalNotchSelection(body, rounds, cancellationToken) ??
            TryRoundToroidalNotchSelection(body, rounds, cancellationToken) ??
            TryRoundAllConcaveLPrismSelection(body, rounds, cancellationToken);
        Brep? bossRootSource = null;
        ordinary ??= TryRoundCircularBossRootSelection(body, rounds, cancellationToken, out bossRootSource);
        Brep? roundSphereSource = null;
        ordinary ??= TryRoundFlatSphereRimSelection(body, rounds, cancellationToken, out roundSphereSource);
        ordinary ??= TryRoundNearFocalPairSelection(body, ordinarySource, rounds, cancellationToken);
        ordinary ??= TryRoundConvexBoreLedgePairSelection(body, ordinarySource, rounds, cancellationToken);
        ordinary ??= TryRoundPlanarLedgeRolloverSelection(body, ordinarySource, rounds, cancellationToken);
        ordinary ??= TryRoundRectangularPocketSelection(body, ordinarySource, rounds, cancellationToken);
        if (ordinary is null && rounds.Length == 1)
        {
            var round = rounds[0];
            var openSource = ordinarySource;
            if (openSource is null && CanAttemptOrdinaryInnerPrismRound(body, round.Edge))
            {
                // Keep the box diagnostic source tied to its original admission.
                cancellationToken.ThrowIfCancellationRequested();
                innerPrismSource = BrepConverter.ToKernel(body, validateTopology: true);
                if (HasConcavePlanarRoundEnds(innerPrismSource, round.Edge))
                    openSource = innerPrismSource;
            }
            if (openSource is not null)
                ordinary = TryRoundOrdinaryOpenSelection(openSource, round, cancellationToken, out resolutionRefusal);
            else if ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) == (7, 15, 10, 7) &&
                     body.Edges[round.Edge.Index] is { Curve: SegmentRecord, CurveLabel: null, NativeCarrier: null })
            {
                cancellationToken.ThrowIfCancellationRequested();
                var prism = BrepConverter.ToKernel(body, validateTopology: true);
                ordinary = TryRoundOrdinaryOpenSelection(prism, round, cancellationToken, out resolutionRefusal, shallowPrism: true);
            }
        }
        cancellationToken.ThrowIfCancellationRequested();
        if (resolutionRefusal.HasValue)
        {
            refusal = resolutionRefusal;
            return false;
        }
        if (ordinary is { } made)
        {
            rounded = made.Body;
            roundFaces = made.Faces;
            return true;
        }

        if (rounds.Length == 1 && ordinarySource is { } paired &&
            TryRoundPairedTransverseCylinderSelection(paired, rounds[0], cancellationToken) is { } withCaps)
        {
            rounded = withCaps.Body;
            roundFaces = withCaps.Faces;
            return true;
        }

        if (rounds is [var chord] && body.Faces is { IsDefault: false, Length: 4 or 5 } &&
            body.Faces.Any(face => face.Draft is not null) &&
            TryRoundDraftedCylinderChordSelection(body, chord, cancellationToken) is { } withChord)
        {
            rounded = withChord.Body;
            roundFaces = withChord.Faces;
            return true;
        }

        if (rounds is [var arc] && body.Faces is { IsDefault: false, Length: 4 or 5 } &&
            body.Faces.Any(face => face.Draft is not null) &&
            TryRoundDraftedCylinderArcSelection(body, arc, cancellationToken) is { } withArc)
        {
            rounded = withArc.Body;
            roundFaces = withArc.Faces;
            return true;
        }

        if (rounds is [var firstStepRound, var secondStepRound] && firstStepRound.Radius == secondStepRound.Radius &&
            body.Faces is { IsDefault: false, Length: 8 } && body.Edges.Length == 18 &&
            body.Vertices is { IsDefault: false, Length: 12 } && body.Loops is { IsDefault: false, Length: 8 } &&
            body.Faces.All(face => face is { Plane: not null, Loops: { IsDefault: false, Length: 1 } }) &&
            TryRoundSteppedWallPairSelection(body, firstStepRound, secondStepRound, cancellationToken) is { } withStep)
        {
            rounded = withStep.Body;
            roundFaces = withStep.Faces;
            return true;
        }

        Brep? planarEndSource = null;
        if (rounds.Length == 1 && !body.Faces.IsDefault && !body.Vertices.IsDefault &&
            ((body.Faces.Length, body.Edges.Length, body.Vertices.Length) == (8, 18, 12) ||
                (body.Faces.Length, body.Edges.Length, body.Vertices.Length) == (7, 15, 10) &&
                body.Edges[rounds[0].Edge.Index].Curve is SegmentRecord) &&
            body.Faces.All(face => face is { Plane: not null, Loops: { IsDefault: false, Length: 1 } }) &&
            TryRoundPlanarCreaseEndSelection(body, rounds[0], cancellationToken, out planarEndSource) is { } withCrease)
        {
            rounded = withCrease.Body;
            roundFaces = withCrease.Faces;
            return true;
        }

        if (rounds is [var ledge] && body.Faces is { IsDefault: false, Length: 8 } &&
            body.Edges.Length == 18 && body.Vertices is { IsDefault: false, Length: 12 } &&
            body.Loops is { IsDefault: false, Length: 8 } && body.Edges[ledge.Edge.Index].Curve is SegmentRecord &&
            TryRoundSlopedLedgeSelection(body, ledge, cancellationToken) is { } withSlopedEnd)
        {
            cancellationToken.ThrowIfCancellationRequested();
            rounded = withSlopedEnd.Body;
            roundFaces = withSlopedEnd.Faces;
            return true;
        }

        if (rounds.Length == 1 && !body.Faces.IsDefault && !body.Vertices.IsDefault &&
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) == (10, 20, 12) &&
            body.Edges[rounds[0].Edge.Index] is
                { Curve: SegmentRecord } or
                { Curve: SplineCurveRecord { Degree: 1, Controls.Length: 2 }, NativeCarrier.Kind: NativeEdgeCarrierKind.BareLine } &&
            TryRoundTangentSeamEndsSelection(body, rounds[0], cancellationToken) is { } withTangentEnds)
        {
            rounded = withTangentEnds.Body;
            roundFaces = withTangentEnds.Faces;
            return true;
        }

        if (rounds.Length == 1 && !body.Faces.IsDefault && !body.Vertices.IsDefault &&
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) == (7, 15, 10) &&
            TryRoundCylinderBossEndSelection(body, rounds[0], cancellationToken) is { } withBossEnd)
        {
            rounded = withBossEnd.Body;
            roundFaces = withBossEnd.Faces;
            return true;
        }

        if (rounds is [var retry] &&
            TryRoundCylinderRetrySelection(body, ordinarySource, retry, cancellationToken) is { } fittedRetry)
        {
            rounded = fittedRetry.Body;
            roundFaces = fittedRetry.Faces;
            return true;
        }

        if (rounds is [var thin] && body.Faces is { IsDefault: false, Length: 11 } &&
            body.Edges.Length == 24 && body.Vertices is { IsDefault: false, Length: 16 } &&
            body.Loops is { IsDefault: false, Length: 12 })
        {
            var stock = BrepConverter.ToKernel(body, validateTopology: true);
            if (stock.TryRoundThinWallBox(thin, 1e-8, cancellationToken, out var thinRounded, out var cylinder, out var fitRadius))
            {
                try
                {
                    var portable = BrepConverter.ToRecordWithRadialUses(thinRounded);
                    portable.ValidateTopology(requireMatchingTrimParameters: true);
                    var read = BrepConverter.ToKernel(portable, validateTopology: true);
                    if (read.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                        read.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                    {
                        cancellationToken.ThrowIfCancellationRequested();
                        rounded = portable;
                        roundFaces = [cylinder];
                        return true;
                    }
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
                {
                    // Keep the normal run-out route when the candidate cannot be published as a strict snapshot.
                }
            }
            if (fitRadius is { } retryRadius)
            {
                cancellationToken.ThrowIfCancellationRequested();
                geometryRefusal = new BrepSelectedRoundRefusal.BreaksThrough(thin.Edge, retryRadius);
                return false;
            }
        }

        if (rounds is [var bridge] && body.Faces is { IsDefault: false, Length: 10 } &&
            body.Edges.Length == 24 && body.Vertices is { IsDefault: false, Length: 16 } &&
            body.Loops is { IsDefault: false, Length: 10 })
        {
            if (TryRoundBridgeOverOpeningSelection(body, bridge, out var fitRadius, cancellationToken) is { } overOpening)
            {
                cancellationToken.ThrowIfCancellationRequested();
                rounded = overOpening.Body;
                roundFaces = overOpening.Faces;
                return true;
            }
            if (fitRadius is { } retryRadius)
            {
                cancellationToken.ThrowIfCancellationRequested();
                geometryRefusal = new BrepSelectedRoundRefusal.CutsThePart(bridge.Edge, retryRadius);
                return false;
            }
        }

        var runOutSource = ordinarySource ?? innerPrismSource ?? bossRootSource ?? roundSphereSource;
        if (rounds is [var sheetRound] && body.Faces is { IsDefault: false } && body.Edges is { IsDefault: false } &&
            body.Vertices is { IsDefault: false } && body.Loops is { IsDefault: false } &&
            ((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) is (2, 7, 6, 2) or (4, 12, 9, 4) ||
             body.Regions is [{ IsExterior: true }] &&
             (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) is (4, 12, 8, 4) or (5, 15, 10, 5) or (3, 10, 8, 3)))
        {
            runOutSource ??= BrepConverter.ToKernel(body, validateTopology: true);
            if (TryRoundOpenSheetSelection(runOutSource, sheetRound, cancellationToken) is { } sheet)
            {
                rounded = sheet.Body;
                roundFaces = sheet.Faces;
                return true;
            }
        }

        if (rounds is [var cuspFirst, var cuspSecond] &&
            TryRoundNativeCuspRolloverSelection(body, runOutSource, cuspFirst, cuspSecond, cancellationToken) is { } cusp)
        {
            rounded = cusp.Body;
            roundFaces = cusp.Faces;
            return true;
        }

        if (TryBlendRunOutCore(body, runOutSource, edges, BrepBlendRunOutKind.Round, radii,
                out rounded, out roundFaces, cancellationToken))
            return true;

        if (body.Faces is { IsDefault: false, Length: 12 } && body.Edges.Length == 24 &&
            body.Vertices is { IsDefault: false, Length: 16 } && body.Loops is { IsDefault: false, Length: 12 } &&
            body.Regions is { IsDefault: false, Length: 3 } && rounds.Length <= 4 && !radii.AsSpan().ContainsAnyExcept(radii[0]))
        {
            try
            {
                var stock = runOutSource ?? BrepConverter.ToKernel(body, validateTopology: true);
                if (ExactRoundBuilder.TryRoundSealedCavityUprights(stock, edges, radii[0], 1e-8, cancellationToken,
                        out var cavity, out var cavityFaces) &&
                    TryValidatePostFootRoundRecord(cavity, cancellationToken, out rounded))
                {
                    roundFaces = [.. cavityFaces];
                    return true;
                }
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                // Leave the ordinary selection unchanged if the cavity candidate cannot be exchanged strictly.
            }
        }

        if (rounds is [var ended] &&
            TryRoundEndSelection(body, planarEndSource, runOutSource, ended, cancellationToken) is { } withEnd)
        {
            rounded = withEnd.Body;
            roundFaces = withEnd.Faces;
            return true;
        }
        if (TryRoundPostFootSeparateEndSelection(body, rounds, cancellationToken) is { } separateEnds)
        {
            rounded = separateEnds.Body;
            roundFaces = separateEnds.Faces;
            return true;
        }
        if (rounds is [var arcRound] && TryRoundDPrismArcEndSelection(body, runOutSource, arcRound, cancellationToken) is { } withArcEnd)
        {
            rounded = withArcEnd.Body;
            roundFaces = withArcEnd.Faces;
            return true;
        }
        if (rounds.Length == 3 && body.Faces is { IsDefault: false, Length: 7 } && body.Edges.Length == 12 &&
            body.Vertices is { IsDefault: false, Length: 8 } && body.Loops is { IsDefault: false, Length: 8 })
        {
            var joinedRib = runOutSource ?? BrepConverter.ToKernel(body, validateTopology: true);
            if (ExactRoundBuilder.TryRoundShortRibMeeting(joinedRib, rounds, 1e-8, cancellationToken, out var meeting, out refusal) &&
                TryValidatePostFootRoundRecord(meeting, cancellationToken, out rounded))
            {
                roundFaces = [.. ExactRoundBuilder.ShortRibMeetingFaces(rounds)];
                return true;
            }
            if (refusal.HasValue)
                return false;
        }
        if (rounds is [var ribRim] && ribRim.Edge.Index == 1 && body.Faces is { IsDefault: false, Length: 10 } &&
            body.Edges.Length == 21 && body.Vertices is { IsDefault: false, Length: 14 } && body.Loops is { IsDefault: false, Length: 11 })
        {
            var ribWithEnds = runOutSource ?? BrepConverter.ToKernel(body, validateTopology: true);
            if (ExactRoundBuilder.IsRestoredShortRibMeeting(ribWithEnds) &&
                ExactRoundBuilder.TryInsertCircularRound(ribWithEnds, ribRim.Edge, ribRim.Radius, out var withRim, out var rimOfRib) &&
                TryValidatePostFootRoundRecord(withRim, cancellationToken, out rounded))
            {
                roundFaces = [rimOfRib];
                return true;
            }
        }
        if (rounds is [var ribTop] && body.Faces is { IsDefault: false, Length: 8 } && body.Edges.Length == 15 &&
            body.Vertices is { IsDefault: false, Length: 10 } && body.Loops is { IsDefault: false, Length: 9 })
        {
            try
            {
                var stock = runOutSource ?? BrepConverter.ToKernel(body, validateTopology: true);
                if (ExactRoundBuilder.TryRoundShortRibTop(stock, ribTop, 1e-8, cancellationToken, out var top, out var ribTopFace) &&
                    TryValidatePostFootRoundRecord(top, cancellationToken, out rounded))
                {
                    roundFaces = [ribTopFace];
                    return true;
                }
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
            {
                // Other selected round paths may handle a different support configuration.
            }
        }
        if (rounds is [var wedgeRound] &&
            TryRoundRevolvedWedgeSelection(body, runOutSource, wedgeRound, cancellationToken) is { } withWedgeRound)
        {
            rounded = withWedgeRound.Body;
            roundFaces = withWedgeRound.Faces;
            return true;
        }
        if (TryRoundNotchSupportBallSelection(body, runOutSource, rounds, cancellationToken) is { } withNotchSupportBall)
        {
            rounded = withNotchSupportBall.Body;
            roundFaces = withNotchSupportBall.Faces;
            return true;
        }
        if (rounds is [var ridge] && ordinarySource is { } ridgeSource &&
            TryRoundPlanarShortRidgeSelection(ridgeSource, ridge, cancellationToken) is { } withRidge)
        {
            rounded = withRidge.Body;
            roundFaces = withRidge.Faces;
            return true;
        }
        return false;
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundRectangularPocketSelection(BrepRecord body,
        Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds.Length is not (4 or 5) || body.Faces is not { IsDefault: false, Length: 11 or 13 } ||
            rounds.Length == 5 && body.Faces.Length != 13)
            return null;
        var straight = 0;
        foreach (var round in rounds)
            if (body.Edges[round.Edge.Index].Curve is SegmentRecord)
                straight++;
        if (straight != 4)
            return null;

        source ??= BrepConverter.ToKernel(body, validateTopology: true);
        if (!(rounds.Length == 4
                ? source.TryRoundRectangularPocketFloor(rounds, 1e-8, token, out var pocket, out var faces)
                : source.TryRoundTouchingPocketRails(rounds, 1e-8, token, out pocket, out faces)))
            return null;
        try
        {
            return TryValidatePostFootRoundRecord(pocket, token, out var record) ? (record, [.. faces]) : null;
        }
        catch (Exception exception) when (exception is ArgumentException or InvalidOperationException or
                                          NotSupportedException or ArithmeticException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundPlanarShortRidgeSelection(
        Brep source, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        if (!ExactRoundBuilder.TryRoundPlanarShortRidge(source, round, 1e-8, cancellationToken, out var candidate, out var made))
            return null;
        try
        {
            var record = BrepConverter.ToRecordWithRadialUses(candidate);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(record, validateTopology: true);
            if (restored.GetMaterialCensus() != (1, 0) ||
                restored.GetFace(made).SurfaceLabel is not CylinderFaceLabel ||
                !restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !restored.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            return (record, [made]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundOpenSheetSelection(Brep source,
        BrepEdgeRound round, CancellationToken cancellationToken)
    {
        if (!source.TryRoundOrthogonalOpenSheet(round.Edge, round.Radius, 1e-8, cancellationToken, out var result, out var made) &&
            !source.TryRoundDegenerateSplineSheet(round.Edge, round.Radius, cancellationToken, out result, out made) &&
            !source.TryRoundOpenSheetRuling(round.Edge, round.Radius, 1e-8, cancellationToken, out result, out made))
            return null;
        try
        {
            var record = BrepConverter.ToRecordWithRadialUses(result);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(record, validateTopology: true);
            if (restored.GetMaterialCensus() != (0, 0) ||
                !restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            return (record, [made]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundBridgeOverOpeningSelection(
        BrepRecord stock, BrepEdgeRound round, out double? fitRadius, CancellationToken cancellationToken)
    {
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        if (!source.TryRoundBridgeOverOpening(round, 1e-8, cancellationToken, out var rounded, out var made, out fitRadius))
            return null;
        try
        {
            var portable = BrepConverter.ToRecordWithRadialUses(rounded);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var read = BrepConverter.ToKernel(portable, validateTopology: true);
            return read.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                read.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? (portable, [made]) : null;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundPlanarCreaseEndSelection(
        BrepRecord stock, BrepEdgeRound round, CancellationToken cancellationToken, out Brep source)
    {
        cancellationToken.ThrowIfCancellationRequested();
        source = BrepConverter.ToKernel(stock, validateTopology: true);
        if (!ExactRoundBuilder.TryRoundPlanarCreaseEnd(source, round, 1e-8, cancellationToken, out var result, out var made) &&
            !ExactRoundBuilder.TryRoundSteppedWallOverflow(source, round, 1e-8, cancellationToken, out result, out made))
            return null;
        try
        {
            var portable = BrepConverter.ToRecordWithRadialUses(result);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            return (portable, [made]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundDraftedCylinderChordSelection(
        BrepRecord stock, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = BrepConverter.ToKernel(stock, validateTopology: true);
            if (!ExactRoundBuilder.TryInsertSelectedDraftedCylinderChordRound(source, round, 1e-8, cancellationToken,
                    out var candidate, out var face) || !TryValidatePostFootRoundRecord(candidate, cancellationToken, out var record))
                return null;
            return (record, [face]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundDraftedCylinderArcSelection(
        BrepRecord stock, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = BrepConverter.ToKernel(stock, validateTopology: true);
            if (!ExactRoundBuilder.TryInsertSelectedDraftedCylinderArcRound(source, round, 1e-8, cancellationToken,
                    out var candidate, out var faces) || !TryValidatePostFootRoundRecord(candidate, cancellationToken, out var record))
                return null;
            return (record, [.. faces]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundEndSelection(BrepRecord stock,
        Brep? planarSource, Brep? cachedSource, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        try
        {
            var source = planarSource;
            if (source is null)
            {
                if (stock.Faces.IsDefault || stock.Vertices.IsDefault || stock.Loops.IsDefault ||
                    (stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length, stock.Loops.Length) is not
                        ((11, 26, 17, 11) or (10, 22, 14, 10) or (8, 18, 12, 8) or (7, 15, 10, 7)))
                    return null;
                source = cachedSource ?? BrepConverter.ToKernel(stock, validateTopology: true);
            }
            if (!ExactRoundBuilder.TryRoundConvexObliquePlanarEnd(source, round, 1e-8, cancellationToken,
                    out var result, out var made) &&
                !ExactRoundBuilder.TryRoundSelectedPlanarStepEnd(source, round.Edge, round.Radius, 1e-8,
                    out result, out made, cancellationToken) &&
                !ExactRoundBuilder.TryRoundPlanarPocketHoleEndOverflow(source, round.Edge, round.Radius, 1e-8,
                    out result, out made, cancellationToken) &&
                !ExactRoundBuilder.TryRoundPlanarNotchChordStock(source, round.Edge, round.Radius, 1e-8, cancellationToken,
                    out result, out made) &&
                !ExactRoundBuilder.TryRoundThreeEdgeStairFirst(source, round, 1e-8, cancellationToken, out result, out made) &&
                !ExactRoundBuilder.TryInsertSelectedTangentCylinderRound(source, round, 1e-8, cancellationToken, out result, out made))
                return null;
            var portable = BrepConverter.ToRecordWithRadialUses(result);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var read = BrepConverter.ToKernel(portable, validateTopology: true);
            if (made.Index != source.Faces.Length || read.GetFace(made).SurfaceLabel is not CylinderFaceLabel ||
                !read.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !read.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            return (portable, [made]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundSteppedWallPairSelection(
        BrepRecord stock, BrepEdgeRound first, BrepEdgeRound second, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            var source = BrepConverter.ToKernel(stock, validateTopology: true);
            if (!ExactRoundBuilder.TryRoundSteppedWallPairedOverflow(source, first, second, 1e-8, cancellationToken,
                    out var result, out var firstFace, out var secondFace))
                return null;
            var portable = BrepConverter.ToRecordWithRadialUses(result);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var read = BrepConverter.ToKernel(portable, validateTopology: true);
            if (!read.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !read.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            return (portable, firstFace.Index < secondFace.Index ? [firstFace, secondFace] : [secondFace, firstFace]);
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundSlopedLedgeSelection(
        BrepRecord stock, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        var source = BrepConverter.ToKernel(stock, validateTopology: true);
        if (!source.TryRoundSlopedLedge(round, 1e-8, cancellationToken, out var rounded, out var face))
            return null;
        try
        {
            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var read = BrepConverter.ToKernel(record, validateTopology: true);
            return read.GetFace(face).SurfaceLabel is CylinderFaceLabel &&
                read.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                read.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? (record, [face]) : null;
        }
        catch (Exception error) when (error is ArgumentException or InvalidOperationException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundTangentSeamEndsSelection(
        BrepRecord stock, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = BrepConverter.ToKernel(stock, validateTopology: true);
            if (!ExactRoundBuilder.TryRoundBetweenTangentSeamEnds(source, round, 1e-8, cancellationToken, out var rounded, out var made))
                return null;
            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var checkedBody = BrepConverter.ToKernel(record, validateTopology: true);
            if (!checkedBody.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !checkedBody.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            return (record, [made]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundCylinderBossEndSelection(
        BrepRecord stock, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        try
        {
            var source = BrepConverter.ToKernel(stock, validateTopology: true);
            if (!ExactRoundBuilder.TryInsertSelectedCylinderBossEndRound(source, round, 1e-8, cancellationToken,
                    out var rounded, out var face))
                return null;
            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var read = BrepConverter.ToKernel(record, validateTopology: true);
            if (!read.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !read.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            return (record, [face]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundPairedTransverseCylinderSelection(
        Brep source, BrepEdgeRound round, CancellationToken cancellationToken)
    {
        try
        {
            if (!ExactRoundBuilder.TryInsertSelectedPairedCylinderRound(source, round, 1e-8, cancellationToken,
                    out var rounded, out var face))
                return null;
            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var checkedBody = BrepConverter.ToKernel(record, validateTopology: true);
            if (!checkedBody.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            cancellationToken.ThrowIfCancellationRequested();
            return (record, [face]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundFlatSphereRimSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken, out Brep? source)
    {
        source = null;
        if (rounds.Length != 2 || rounds[0].Radius != rounds[1].Radius || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (2, 3, 3) ||
            body.Edges[rounds[0].Edge.Index].CurveLabel is not CircleRecord || body.Edges[rounds[1].Edge.Index].CurveLabel is not CircleRecord ||
            !body.Faces.Any(face => face is { SurfaceLabel: SphereSurfaceRecord }))
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!ExactRoundBuilder.TryRoundFlatSphereRim(source, rounds[0], rounds[1], 1e-8, cancellationToken,
                out var rounded, out var first, out var last))
            return null;
        try
        {
            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            cancellationToken.ThrowIfCancellationRequested();
            return (record, [first, last]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundCircularBossRootSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken, out Brep? source)
    {
        source = null;
        if (rounds.Length != 2 || rounds[0].Radius != rounds[1].Radius || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) is not ((7, 15, 10) or (8, 19, 13)) ||
            body.Edges[rounds[0].Edge.Index].CurveLabel is not CircleRecord || body.Edges[rounds[1].Edge.Index].CurveLabel is not CircleRecord)
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        source = BrepConverter.ToKernel(body, validateTopology: true);
        Brep? result;
        BrepFaceId first, last;
        var inserted = body.Faces.Length == 8
            ? ExactRoundBuilder.TryInsertSeparatedCircularBossRootPair(source, rounds[0], rounds[1], 1e-8,
                out result, out first, out last, cancellationToken)
            : ExactRoundBuilder.TryInsertCircularBossRootPair(source, rounds[0], rounds[1], 1e-8,
                out result, out first, out last, cancellationToken);
        if (!inserted || result is null)
            return null;
        try
        {
            var record = BrepConverter.ToRecordWithRadialUses(result);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            return (record, [first, last]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool CanAttemptOrdinaryInnerPrismRound(BrepRecord body, BrepEdgeId guide) =>
        !body.Faces.IsDefault && !body.Vertices.IsDefault && (body.Faces.Length, body.Edges.Length, body.Vertices.Length) == (8, 18, 12) &&
        body.Edges[guide.Index] is { Curve: SegmentRecord, CurveLabel: null, StartVertex: int first, EndVertex: int last } && first != last &&
        body.Faces.All(face => face is { Plane: not null, Loops: { IsDefault: false, Length: 1 } });

    private static bool HasConcavePlanarRoundEnds(Brep source, BrepEdgeId guide)
    {
        const double smoothAngle = 1e-6;
        var edge = source.GetEdge(guide);
        try
        {
            return edge.StartVertex is { } first && edge.EndVertex is { } last &&
                source.GetEdgeConvexityAtVertex(guide, first, smoothAngle) is false &&
                source.GetEdgeConvexityAtVertex(guide, last, smoothAngle) is false;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool ProvesSmoothSelectedRoundRefusal(Brep source, BrepEdgeId id, CancellationToken cancellationToken)
    {
        if (!source.IsManifoldSolid || source.GetMaterialCensus() != (1, 0) ||
            source.GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face ||
            source.GetEdge(id) is not { Curve: LineSegment3d line, Interval: { Min: 0, Max: 1 } } edge ||
            !line.End.OffsetFrom(line.Start).TryNormalizeDirection(out var direction))
            return false;

        var hasMaterialShell = false;
        foreach (var shell in source.Shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (source.GetRegion(shell.Region).IsVoid)
                continue;
            if (hasMaterialShell)
                return false;
            hasMaterialShell = true;
        }
        if (!hasMaterialShell)
            return false;

        try
        {
            if (!source.TryReadRadialFaceSides(first.Face, second.Face, out var a, out var b, requireMaterial: true) ||
                (a.IsReversed != first.IsUpper) == (b.IsReversed != second.IsUpper) ||
                !TryReadUse(first, out var firstTrim, out var firstSupport) ||
                !TryReadUse(second, out var secondTrim, out var secondSupport))
                return false;
            var cylinder = (firstSupport, secondSupport) switch
            {
                (CylinderSurface3d value, PlanarSurface3d) => value,
                (PlanarSurface3d, CylinderSurface3d value) => value,
                _ => null,
            };
            if (cylinder is null || direction.Cross(cylinder.Frame.ZAxis).Length > 1e-12)
                return false;
            var ruling = firstSupport is CylinderSurface3d ? firstTrim : secondTrim;
            if ((ruling.Start.X == ruling.End.X) == (ruling.Start.Y == ruling.End.Y) ||
                !source.TryBoundEdgeTrimGap(id, Math.Max(source.Tolerance, edge.Tolerance), out _, cancellationToken))
                return false;

            // Native preparation rejects a sub-crease sample at .34 before defining Smooth at all five stations.
            const double halfDegree = Math.PI / 360;
            var parameter = edge.Interval.Evaluate(.34);
            var threshold = Math.Cos(Math.PI / 2 - halfDegree);
            return source.TryGetEdgeUseBinormal(first, parameter, a, out var frameA) &&
                source.TryGetEdgeUseBinormal(second, parameter, b, out var frameB) && frameA.Binormal.Dot(frameB.Binormal) <= 0 &&
                (Math.Abs(frameA.Binormal.Dot(frameB.FaceNormal)) < threshold || Math.Abs(frameB.Binormal.Dot(frameA.FaceNormal)) < threshold) &&
                source.IsRadialSectorTangent(first, a, halfDegree, cancellationToken: cancellationToken) == true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }

        bool TryReadUse(BrepEdgeUseReference use, out LineSegment3d trim,
            [NotNullWhen(true)] out ISurface3d? support)
        {
            trim = default;
            support = null;
            var face = source.GetFace(use.Face);
            var held = source.GetLoopTrim(new(use.Face, false), face.Loops[use.LoopIndex], use.TrimIndex);
            if (held.Edge != id || held.IsReversed != use.IsUpper || held.ParameterCurve is not LineSegment3d lineTrim ||
                !lineTrim.Start.IsFinite || !lineTrim.End.IsFinite || lineTrim.Start.Z != 0 || lineTrim.End.Z != 0 ||
                face is not { ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null, SurfaceLabel: null or CylinderFaceLabel })
                return false;
            trim = lineTrim;
            support = face.Plane;
            if (support is null && face.Surface.TryRecognizeAnalyticSupport(0, out var exact, cancellationToken))
                support = exact.Support;
            return support is PlanarSurface3d or CylinderSurface3d;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundBentTubeRimSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 1 || body.Faces.IsDefault || body.Vertices.IsDefault || body.Loops.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (3, 3, 2, 3) ||
            body.Faces.Any(face => !HasSupportedCircularRimMetadata(face)) ||
            body.Edges[rounds[0].Edge.Index] is not { StartVertex: int start, EndVertex: int end } || start != end)
            return null;
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var (edge, radius) = rounds[0];
        if (!ExactRoundBuilder.TryInsertBentTubeRim(source, edge, radius, source.Tolerance, cancellationToken,
                out var rounded, out var face))
            return null;
        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [face]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundClosedRimSelection(BrepRecord body,
        Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds is not [var selected] || body.Faces.IsDefault || body.Vertices.IsDefault || body.Loops.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (3, 3, 2, 3) ||
            body.Edges[selected.Edge.Index] is not { StartVertex: int start, EndVertex: int end,
                Curve: SplineCurveRecord { Degree: 3, Controls.Length: 4, Weights.IsDefaultOrEmpty: true } } || start != end)
            return null;

        source ??= BrepConverter.ToKernel(body, validateTopology: true);
        if (!ExactRoundBuilder.TryPrepareClosedRimMitre(source, selected, source.Tolerance, out var prepared, cancellationToken) ||
            !ExactRoundBuilder.TryAssembleClosedRimRound(source, prepared, out var rounded, out var faces, cancellationToken))
            return null;

        var record = BrepConverter.ToRecordWithRadialUses(rounded);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [.. faces]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundConsumedCylinderWallSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 1 || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (3, 3, 2) ||
            body.Edges[rounds[0].Edge.Index] is not { StartVertex: int start, EndVertex: int end } || start != end)
            return null;

        var (edge, radius) = rounds[0];
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!ExactRoundBuilder.TryRoundConsumedCylinderWall(source, edge, radius, 1e-8, cancellationToken,
                out var result, out var face))
            return null;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [face]);
    }

    private const double CircularRimProofReach = 1e-8;

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundConsumedDiscWallSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 2 || rounds[0].Radius != rounds[1].Radius || body.Faces.IsDefault || body.Vertices.IsDefault ||
            body.Loops.IsDefault || (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) != (3, 3, 2, 3) ||
            !IsPairedRoundRimRecord(body.Edges[rounds[0].Edge.Index]) || !IsPairedRoundRimRecord(body.Edges[rounds[1].Edge.Index]))
            return null;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!ExactRoundBuilder.TryRoundConsumedDiscWall(source, rounds[0], rounds[1], CircularRimProofReach, cancellationToken,
                out var result, out var lower, out var upper))
            return null;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        if (!restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !restored.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [lower, upper]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundRetainedRevolvedWallSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 1 || body.Faces.IsDefault || body.Vertices.IsDefault ||
            body.Edges[rounds[0].Edge.Index] is not { StartVertex: int start, EndVertex: int end,
                CurveLabel: null or CircleRecord, NativeCarrier: null, MassAttribute: null, IsRayTraversalReversed: false } ||
            start != end)
            return null;

        var simpleCappedWall = (body.Faces.Length, body.Edges.Length, body.Vertices.Length) == (3, 3, 2);
        var hasCylinderLabel = body.Faces.Count(face => face is { SurfaceLabel: CylinderSurfaceRecord }) == 1;
        var hasConicalWallCandidate = simpleCappedWall && body.Faces.Count(face => face is { Plane: not null }) == 2 &&
            body.Faces.Count(face => face is { Plane: null, Surface: not null, SurfaceLabel: null or ConeSurfaceRecord }) == 1;
        if (!hasConicalWallCandidate && !hasCylinderLabel)
            return null;
        BrepFaceId? retainedFarCap = null;
        if (!hasConicalWallCandidate && !simpleCappedWall)
        {
            for (var index = 0; index < body.Faces.Length; index++)
            {
                var candidate = body.Faces[index];
                if (candidate is { Plane: not null } or { SurfaceLabel: CylinderSurfaceRecord })
                    continue;
                if (retainedFarCap.HasValue || candidate is not { Surface: SplineSurfaceRecord, SurfaceLabel: null } ||
                    !HasSupportedCircularRimMetadata(candidate))
                    return null;
                retainedFarCap = new(index);
            }
        }

        var (edge, radius) = rounds[0];
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        cancellationToken.ThrowIfCancellationRequested();
        var anchor = new BrepVertexId(start);
        // The source rim and seam vertex each split between the contacts. Their mass has no
        // unambiguous destination. The two adjacent faces retain their own supports and IDs.
        if (source.GetVertex(anchor).MassAttribute is not null ||
            source.GetMaterialCensus() != (1, 0) || source.GetCertifiedVolumeSign() != BrepVolumeSign.Positive ||
            source.GetRadialEdgeUses(edge) is not [var a, var b] || a.Face == b.Face ||
            !HasSupportedCircularRimMetadata(body.Faces[a.Face.Index]) ||
            !HasSupportedCircularRimMetadata(body.Faces[b.Face.Index]))
            return null;

        var first = source.GetFace(a.Face);
        var firstIsWall = hasCylinderLabel ? first.SurfaceLabel is CylinderFaceLabel : first.Plane is null;
        var wallId = firstIsWall ? a.Face : b.Face;
        var capId = firstIsWall ? b.Face : a.Face;
        var wall = source.GetFace(wallId);
        var cap = source.GetFace(capId);
        if (!AffineSurfaceChart.TryCreate(cap.Surface, out _))
            return null;
        if (wall.SurfaceLabel is CylinderFaceLabel cylinder)
        {
            if (!wall.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                return null;
            if (retainedFarCap is { } far &&
                !IsRetainedCylinderFarDisk(source, edge, wallId, far, cylinder))
                return null;
        }
        else if (!hasConicalWallCandidate || !wall.NurbsForm.TryRecognizeAnalyticSupport(0, out var support, cancellationToken) ||
            support.Support is not ConeSurface3d)
            return null;

        if (simpleCappedWall && wall.SurfaceLabel is CylinderFaceLabel endCylinder && radius == endCylinder.Radius &&
            ExactRoundBuilder.TryRoundRadiusMatchedCylinderRim(source, edge, radius, 1e-7,
                cancellationToken, out var hemisphere, out var hemisphereId))
        {
            var hemispherical = BrepConverter.ToRecordWithRadialUses(hemisphere);
            hemispherical.ValidateTopology(requireMatchingTrimParameters: true);
            return (hemispherical, [hemisphereId]);
        }

        if (simpleCappedWall && ExactRoundBuilder.TryRoundPrimitiveCylinderRim(source, edge, radius, CircularRimProofReach,
                out var primitiveRound, out var primitiveFace))
        {
            var portable = BrepConverter.ToRecordWithRadialUses(primitiveRound);
            portable.ValidateTopology(requireMatchingTrimParameters: true);
            var restored = BrepConverter.ToKernel(portable, validateTopology: true);
            if (!restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !restored.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            return (portable, [primitiveFace]);
        }

        if (!retainedFarCap.HasValue && source.TryRoundConsumedThroughBore(edge, radius, CircularRimProofReach, cancellationToken,
                out var consumedFace) is { } consumedBore)
        {
            var consumedRecord = BrepConverter.ToRecordWithRadialUses(consumedBore);
            consumedRecord.ValidateTopology(requireMatchingTrimParameters: true);
            return (consumedRecord, [consumedFace]);
        }

        if (!ExactRoundBuilder.TryInsertCircularRound(source, edge, radius, out var inserted, out var face) ||
            !ReferenceEquals(cap.NurbsForm, inserted.GetFace(capId).NurbsForm) ||
            retainedFarCap.HasValue && !HasContinuedCylinderSeam(source, inserted, wallId) ||
            !TryRetainCircularRimMetadata(source, inserted, edge, anchor, wallId, capId, out var result) ||
            result.GetMaterialCensus() != (1, 0) ||
            !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return null;

        for (var index = 0; index < result.Edges.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (index < source.Edges.Length && ReferenceEquals(source.Edges[index].Curve, result.Edges[index].Curve))
                continue;

            var id = new BrepEdgeId(index);
            if (!result.TryBoundEdgeTrimGap(id, result.GetCircularRimTrimProofReach(id, CircularRimProofReach), out _, cancellationToken))
                return null;
        }

        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [face]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundThroughRectangularFeature(
        BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        var size = (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length);
        var paired = size == (16, 36, 24, 18);
        if (rounds is not [var round] || (!paired && size != (11, 24, 16, 12)) ||
            !body.Faces.Any(f => f.Loops.Length == (paired ? 3 : 2)) || body.Faces.Any(f => f.SurfaceLabel is not null))
            return null;
        var stock = source ?? BrepConverter.ToKernel(body, validateTopology: true);
        BrepFaceId band;
        var result = paired ? stock.RoundThroughPocketAndBoss(round, token, out band) :
            stock.RoundThroughRectangularFeature(round, token, out band);
        if (result is null) return null;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var checkedBody = BrepConverter.ToKernel(record, validateTopology: true);
        if (!checkedBody.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !checkedBody.CheckOutwardSolid(cancellationToken: token).IsOutward) return null;
        return (record, [band]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundCrossBoreRim(BrepRecord source,
        Brep? kernel, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var round] || source.Faces.Length != 4 || source.Edges.Length > 64 ||
            source.Faces.Count(f => f.SurfaceLabel is CylinderSurfaceRecord) != 2 ||
            !source.Faces.Any(f => f.Loops.Length == 3)) return null;
        kernel ??= BrepConverter.ToKernel(source, validateTopology: true);
        if (CrossBoreRimRound.TryCreate(kernel, round, token) is not { } result) return null;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return (record, [new BrepFaceId(kernel.Faces.Length)]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundIndependentFeatureChains(
        BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds.Length is < 1 or > 2 || body.Faces.Length is not (10 or 11) || body.Edges.Length > 256 ||
            body.Vertices.Length > 256 || body.Faces.Count(f => f.Loops.Length == 2) != 2 ||
            !body.Faces.Any(f => f.SurfaceLabel is CylinderSurfaceRecord)) return null;
        var stock = source ?? BrepConverter.ToKernel(body, validateTopology: true);
        if (stock.RoundIndependentFeatureChains(rounds, 1e-8, token, out var made) is not { } joined) return null;
        var record = BrepConverter.ToRecordWithRadialUses(joined);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        if (!restored.IsManifoldSolid || !restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !restored.CheckOutwardSolid(cancellationToken: token).IsOutward) return null;
        return (record, [.. made]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundBoxWithKeptConicalBoss(
        BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var round] || body.Faces.Length != 8 || body.Edges.Length > 256 ||
            body.Edges[round.Edge.Index] is not { StartVertex: { } from, EndVertex: { } to } || from == to ||
            !body.Faces.Any(f => f.SurfaceLabel is ConeSurfaceRecord) || !body.Faces.Any(f => f.Loops.Length == 2))
            return null;
        var stock = source ?? BrepConverter.ToKernel(body, validateTopology: true);
        if (stock.RoundBoxWithKeptConicalBoss(round, 1e-8, token, out var band) is not { } result) return null;
        var portable = BrepConverter.ToRecordWithRadialUses(result);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(portable, validateTopology: true);
        if (!restored.IsManifoldSolid || !restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !restored.CheckOutwardSolid(cancellationToken: token).IsOutward) return null;
        return (portable, [band]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundThroughUprightCircularFeature(
        BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var round] || body.Faces.Length != 8 || body.Edges.Length > 32 ||
            body.Edges[round.Edge.Index] is not { StartVertex: { } from, EndVertex: { } to } || from == to ||
            !body.Faces.Any(f => f.Loops.Length == 2) || !body.Faces.Any(f => f.SurfaceLabel is CylinderSurfaceRecord))
            return null;
        var stock = source ?? BrepConverter.ToKernel(body, validateTopology: true);
        if (stock.RoundThroughUprightCircularFeature(round, token, out var band) is not { } built) return null;
        var result = BrepConverter.ToRecordWithRadialUses(built);
        result.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(result, validateTopology: true);
        if (!restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !restored.CheckOutwardSolid(cancellationToken: token).IsOutward) return null;
        return (result, [band]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundEdgeWithClearCircularFeature(
        BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var round] || body.Faces.Length != 8 || body.Edges.Length > 256 ||
            body.Edges[round.Edge.Index] is not { StartVertex: { } from, EndVertex: { } to } || from == to ||
            !body.Faces.Any(f => f.Loops.Length == 2) || !body.Faces.Any(f => f.SurfaceLabel is CylinderSurfaceRecord))
            return null;
        return TryRoundEdgePiecewise(body, round, out var rounded, out var face, out _, cancellationToken: token)
            ? (rounded, [face]) : null;
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundRimWithKeptBoss(
        BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token, out BrepSelectedRoundRefusal? refusal)
    {
        refusal = null;
        if (rounds is not [var round] || body.Faces.Length != 5 ||
            body.Edges[round.Edge.Index] is not { StartVertex: { } start, EndVertex: { } end } || start != end ||
            !body.Faces.Any(face => face.Loops.Length == 2) ||
            !body.Faces.Any(face => face.SurfaceLabel is CylinderSurfaceRecord))
            return null;
        var stock = source ?? BrepConverter.ToKernel(body, validateTopology: true);
        if (stock.RoundRimWithKeptBoss(round, token, out var band, out var material) is not { } result)
        {
            if (material is { } contact)
                refusal = new BrepSelectedRoundRefusal.RoundIntoMaterial(round.Edge, contact.Support, contact.Wall);
            return null;
        }
        var portable = BrepConverter.ToRecordWithRadialUses(result);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(portable, validateTopology: true);
        if (!restored.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !restored.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        return (portable, [band]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundRetainedConicalRimSelection(
        BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken token)
    {
        if (rounds is not [var round] || body.Faces.IsDefault ||
            body.Edges[round.Edge.Index] is not { StartVertex: int start, EndVertex: int end, MassAttribute: null,
                NativeCarrier: null, CurveLabel: null or CircleRecord, IsRayTraversalReversed: false } ||
            start != end || !body.Faces.Any(face => face is { SurfaceLabel: ConeSurfaceRecord, Loops.Length: 2 }))
            return null;

        source ??= BrepConverter.ToKernel(body, validateTopology: true);
        token.ThrowIfCancellationRequested();
        if (source.GetVertex(new(start)).MassAttribute.HasValue ||
            source.GetRadialEdgeUses(round.Edge) is not [var first, var second] || first.Face == second.Face)
            return null;
        var (wallId, capId) = source.GetFace(first.Face).SurfaceLabel is ConeFaceLabel
            ? (first.Face, second.Face) : (second.Face, first.Face);
        var wall = source.GetFace(wallId);
        var cap = source.GetFace(capId);
        if (wall is not { SurfaceLabel: ConeFaceLabel, Loops: [_, var innerLoop] } ||
            !AffineSurfaceChart.TryCreate(cap.Surface, out _) ||
            !ExactRoundBuilder.TryInsertCircularRound(source, round.Edge, round.Radius, out var result, out var addedFace) ||
            !ReferenceEquals(wall.NurbsForm, result.GetFace(wallId).NurbsForm) ||
            !ReferenceEquals(source.GetLoop(innerLoop), result.GetLoop(innerLoop)))
            return null;

        try
        {
            return TryValidatePostFootRoundRecord(result, token, out var record) ? (record, [addedFace]) : null;
        }
        catch (Exception exception) when (exception is ArgumentException or InvalidOperationException or
                                          NotSupportedException or ArithmeticException)
        {
            return null;
        }
    }

    private static bool IsRetainedCylinderFarDisk(Brep source, BrepEdgeId selected, BrepFaceId wallId, BrepFaceId farId,
        CylinderFaceLabel cylinder)
    {
        var cap = source.GetFace(farId);
        var wall = source.GetFace(wallId);
        if (wall.ModeledDomain is not null || wall.Loops.Length != 1 || cap.Loops is not [var loop] ||
            cap.Surface is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true } ||
            !AffineSurfaceChart.TryCreate(cap.Surface, out var plane) ||
            plane.Frame.ZAxis.Cross(cylinder.Frame.ZAxis).Length > 128 * (Math.BitIncrement(1d) - 1d))
            return false;
        var contour = source.GetLoop(loop);
        if (contour.TrimCount != 1 || contour.GetTrim(0).Edge is not { } ring || ring == selected ||
            source.GetEdge(ring) is not { StartVertex: { } start, EndVertex: { } end } || start != end ||
            source.GetRadialEdgeUses(ring) is not [var a, var b])
            return false;
        return a.Face == farId && b.Face == wallId || a.Face == wallId && b.Face == farId;
    }

    private static bool HasContinuedCylinderSeam(Brep source, Brep result, BrepFaceId wall)
    {
        if (result.GetFace(wall).ModeledDomain is null)
            return false;
        foreach (var use in source.GetLoop(source.GetFace(wall).Loops[0]).Edges)
        {
            var old = source.GetEdge(use.Edge);
            var continued = result.GetEdge(use.Edge);
            if (old.Curve is LineSegment3d && ReferenceEquals(old.Curve, continued.Curve) &&
                continued.Interval.Length < old.Interval.Length && continued.Interval.IsContainedBy(old.Interval) &&
                source.GetRadialEdgeUses(use.Edge) is [var a, var b] && a.Face == wall && b.Face == wall && a.IsUpper != b.IsUpper)
                return true;
        }
        return false;
    }

    private static bool HasSupportedCircularRimMetadata(FaceRecord face) =>
        face is { ProceduralBlend: null, ScrewSweep: null, NativeScrewSweepProvenance: null, Draft: null };

    private static bool TryRetainCircularRimMetadata(Brep source, Brep inserted, BrepEdgeId selected, BrepVertexId anchor,
        BrepFaceId wall, BrepFaceId cap, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        var vertices = inserted.Vertices.ToArray();
        var edges = inserted.Edges.ToArray();
        var loops = inserted.Loops.ToArray();
        var faces = inserted.Faces.ToArray();
        var before = source.GetEdge(selected);
        var rail = edges[selected.Index];
        if (rail.StartVertex != anchor || rail.EndVertex != anchor)
            return false;
        if (before.CurveLabel is Circle3d named)
        {
            if (rail.Curve is not BSplineCurve spline ||
                !spline.TryReadOffsetCircle(CircularRimProofReach, out var fitted, out _) ||
                !Frame3d.TryReadOrthonormalAxes(fitted.Center, named.Frame.XAxis, named.Frame.YAxis, out var movedFrame) ||
                !HomogeneousBSplineCurve.MatchesConic(spline, movedFrame, fitted.Radius, fitted.Radius))
                return false;
            rail = rail with { CurveLabel = new Circle3d(movedFrame, fitted.Radius) };
        }
        // Only the first rail and its vertex retain the original topology IDs. The added rail,
        // vertex and meridian use their own tolerances produced by the insertion.
        edges[selected.Index] = rail with { Tolerance = before.Tolerance };
        vertices[anchor.Index] = vertices[anchor.Index] with { Tolerance = source.GetVertex(anchor).Tolerance };
        faces[wall.Index] = faces[wall.Index].WithTolerance(source.GetFace(wall).Tolerance);
        faces[cap.Index] = faces[cap.Index].WithTolerance(source.GetFace(cap).Tolerance);

        for (var index = 0; index < source.Edges.Length; index++)
        {
            var old = source.Edges[index];
            var shortened = edges[index];
            if (index == selected.Index || ReferenceEquals(old.Curve, shortened.Curve))
                continue;
            if (old.CurveLabel is not null)
                return false;
            if (old.IsNativeBareLine is { } bareLine)
            {
                var basis = old.NativeLineBasis;
                // A clamped affine spline on the unit interval has the same clock as its control chord.
                if (!bareLine && old.Interval == new ParameterInterval(0, 1) &&
                    old.Curve is BSplineCurve { Degree: 1, DomainStart: 0, DomainEnd: 1, Weights.IsEmpty: true,
                        ControlPoints: [var first, var last] })
                    basis = new LineSegment3d(first, last);
                if (basis is not { } line ||
                    !TryRetainCircularRimLineClock(old, shortened, line, bareLine, new(index), loops, out edges[index]))
                    return false;
            }
            else if (old.Interval != shortened.Interval)
                return false;
        }

        result = new Brep(vertices, edges, loops, faces, inserted.Shells.ToArray(), inserted.Regions.ToArray(), inserted.Tolerance);
        return true;
    }

    private static bool TryRetainCircularRimLineClock(BrepEdge original, BrepEdge shortened, LineSegment3d basis,
        bool bareLine, BrepEdgeId seam, BrepLoop[] loops, out BrepEdge result)
    {
        result = default;
        var delta = basis.End.OffsetFrom(basis.Start);
        var coordinate = Math.Abs(delta.X) == delta.MaximumMagnitude ? 0 : Math.Abs(delta.Y) == delta.MaximumMagnitude ? 1 : 2;
        var component = coordinate == 0 ? delta.X : coordinate == 1 ? delta.Y : delta.Z;
        if (!(Math.Abs(component) > 0))
            return false;

        var first = ReadParameter(shortened.Curve.Evaluate(shortened.Interval.Min));
        var last = ReadParameter(shortened.Curve.Evaluate(shortened.Interval.Max, SplineKnotSide.Left));
        if (!(first < last) || (first, last) == (0d, 1d))
            return false;
        var start = EvaluateBasis(first);
        var end = EvaluateBasis(last);
        if (start == end || !start.IsFinite || !end.IsFinite)
            return false;

        var interval = new ParameterInterval(first, last);
        var curve = new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(interval);
        // Keeping the original basis is valid only when its retained subspan corresponds over
        // the full clock to the newly shortened seam, including both endpoint vertices.
        if (!shortened.Curve.TryBoundCorrespondenceGap(shortened.Interval, curve, interval, out var gap) ||
            gap > CircularRimProofReach)
            return false;

        for (var index = 0; index < loops.Length; index++)
        {
            BrepTrim[]? replacement = null;
            var loop = loops[index];
            for (var trimIndex = 0; trimIndex < loop.TrimCount; trimIndex++)
            {
                var trim = loop.GetTrim(trimIndex);
                if (trim.Edge != seam)
                    continue;
                if (trim.ParameterCurve is not LineSegment3d uv)
                    return false;
                replacement ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                var parameters = new BSplineCurve2d(1,
                    [new(uv.Start.X, uv.Start.Y), new(uv.End.X, uv.End.Y)], [first, first, last, last]);
                replacement[trimIndex] = trim with { ParameterCurve = parameters };
            }
            if (replacement is not null)
                loops[index] = new BrepLoop(replacement, loop.Vertex);
        }

        result = (shortened with { Curve = curve, Interval = interval }).WithNativeCarrier(bareLine, bareLine ? basis : null);
        return result.IsNativeBareLine == bareLine;

        double ReadParameter(Point3d point) => original.Interval.Clamp((Read(point) - Read(basis.Start)) / component);
        double Read(Point3d point) => coordinate == 0 ? point.X : coordinate == 1 ? point.Y : point.Z;
        Point3d EvaluateBasis(double t) => new(Math.FusedMultiplyAdd(t, delta.X, basis.Start.X),
            Math.FusedMultiplyAdd(t, delta.Y, basis.Start.Y), Math.FusedMultiplyAdd(t, delta.Z, basis.Start.Z));
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundSingleCurvedPrismSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 1 || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (9, 21, 14))
            return null;

        var (edge, radius) = rounds[0];
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var result = source.TryRoundAxialAcrossCylinderSeam(edge, radius, 1e-8, cancellationToken, out var face);
        if (result is null)
        {
            if (body.Faces.Count(candidate => candidate is { SurfaceLabel: CylinderSurfaceRecord }) != 1 ||
                body.Edges[edge.Index] is not { CurveLabel: null, Curve: SegmentRecord } ||
                !ExactRoundBuilder.TryRoundOuterLPrism(source, rounds[0], 1e-8, cancellationToken, out result, out face))
                return null;
            try
            {
                return Publish(result, face);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }
        return Publish(result, face);

        (BrepRecord Body, ImmutableArray<BrepFaceId> Faces) Publish(Brep rounded, BrepFaceId made)
        {
            var record = BrepConverter.ToRecordWithRadialUses(rounded);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            cancellationToken.ThrowIfCancellationRequested();
            return (record, [made]);
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundAxialKnifeSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 1 || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (6, 12, 8))
            return null;

        var (edge, radius) = rounds[0];
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var result = source.TryRoundAxialKnifeEdge(edge, radius, 1e-8, cancellationToken, out var face);
        if (result is null)
            return null;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [face]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundTightPocketSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (body.Faces.IsDefault || body.Vertices.IsDefault)
            return null;
        var firstRoundFace = (rounds.Length, body.Faces.Length, body.Edges.Length, body.Vertices.Length) switch
        {
            (5, 12, 30, 20) => 12,
            (7, 11, 24, 16) => 11,
            (8, 15, 36, 24) => 15,
            _ => -1,
        };
        if (firstRoundFace < 0)
            return null;

        const double tolerance = 1e-8;
        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var result = rounds.Length == 7 ? source.TryRoundTray(rounds, tolerance, cancellationToken) :
            rounds.Length == 5 ? source.TryRoundTightConcavePocket(rounds, tolerance, cancellationToken) :
            source.TryRoundTightClosedPocket(rounds, tolerance, cancellationToken);
        if (result is null)
            return null;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [.. Enumerable.Range(firstRoundFace, record.Faces.Length - firstRoundFace).Select(index => new BrepFaceId(index))]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundTightBoxSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken)
    {
        if (rounds.Length != 8 || body.Faces.IsDefault || body.Vertices.IsDefault ||
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length) != (10, 24, 16))
            return null;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        var result = source.TryRoundTightConvexBox(rounds, 1e-8, cancellationToken);
        if (result is null)
            return null;
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        cancellationToken.ThrowIfCancellationRequested();
        return (record, [.. Enumerable.Range(10, 8).Select(index => new BrepFaceId(index))]);
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundOrdinaryBoxSelection(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, CancellationToken cancellationToken, out BrepRoundTooSmallRefusal? refusal, out Brep? source)
    {
        refusal = null;
        source = null;
        // The exact rectangular builder requires this topology. Let other bodies go straight to run-out planning.
        if (rounds.Length is > 4 and not (11 or 12) || body.Vertices.IsDefault || body.Faces.IsDefault ||
            body.Vertices.Length != 8 || body.Edges.Length != 12 || body.Faces.Length != 6)
            return null;

        const double tolerance = 1e-8;
        if (rounds.Length == 12)
            return TryRoundOrdinaryWholeBox(body, rounds, tolerance, cancellationToken, out refusal);

        source = BrepConverter.ToKernel(body, validateTopology: true);
        if (rounds.Length == 11)
            return TryRoundMitredBoxSelection(body, source, rounds, tolerance, cancellationToken, out refusal);

        Span<int> faceForSelection = stackalloc int[rounds.Length];
        if (!TryBuildParallelBoxRounds(body, source, rounds, faceForSelection, out var result, tolerance,
                out refusal, cancellationToken))
        {
            if (refusal.HasValue)
                return null;

            cancellationToken.ThrowIfCancellationRequested();
            if (TryBuildBoxCornerRound(body, source, rounds, tolerance, out var corner, out var cornerFaces))
            {
                body.ValidateTopology(requireMatchingTrimParameters: true);
                var cornerRecord = BrepConverter.ToRecordWithRadialUses(corner);
                cornerRecord.ValidateTopology(requireMatchingTrimParameters: true);
                return (cornerRecord, cornerFaces.Sort(static (left, right) => left.Index.CompareTo(right.Index)));
            }

            if (!ExactRoundBuilder.TryRoundFullBoxEnds(source, rounds, tolerance, cancellationToken, out var full))
                return rounds.Length == 2
                    ? TryRoundMitredBoxSelection(body, source, rounds, tolerance, cancellationToken, out refusal)
                    : null;
            var fullRecord = BrepConverter.ToRecordWithRadialUses(full);
            fullRecord.ValidateTopology(requireMatchingTrimParameters: true);
            ImmutableArray<BrepFaceId> ends = [.. Enumerable.Range(0, fullRecord.Faces.Length)
                .Where(i => fullRecord.Faces[i].SurfaceLabel is CylinderSurfaceRecord).Select(i => new BrepFaceId(i))];
            return ends.Length == rounds.Length / 2 ? (fullRecord, ends) : null;
        }
        cancellationToken.ThrowIfCancellationRequested();

        body.ValidateTopology(requireMatchingTrimParameters: true);
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        faceForSelection.Sort();
        var faces = ImmutableArray.CreateBuilder<BrepFaceId>(faceForSelection.Length);
        foreach (var index in faceForSelection)
            faces.Add(new(index));
        return (record, faces.MoveToImmutable());
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundOrdinaryOpenSelection(Brep source, BrepEdgeRound round,
        CancellationToken cancellationToken, out BrepRoundTooSmallRefusal? refusal, bool shallowPrism = false)
    {
        const double tolerance = 1e-8;
        var planar = shallowPrism
            ? ExactRoundBuilder.TryInsertShallowPlanarPrismRound(source, round, tolerance, cancellationToken,
                out var result, out var made, out refusal)
            : ExactRoundBuilder.TryInsertSelectedPlanarEndedRound(source, round, tolerance, cancellationToken,
                out result, out made, out refusal);
        if (refusal.HasValue)
            return null;

        try
        {
            if (!planar && (shallowPrism || !source.TryRoundSelectedCylinderRulingEdge(round, tolerance, cancellationToken, out result, out made) &&
                !ExactRoundBuilder.TryRoundConsumedPlanarWall(source, round, tolerance, cancellationToken, out result, out made)) ||
                result is null || !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;

            var record = BrepConverter.ToRecordWithRadialUses(result);
            record.ValidateTopology(requireMatchingTrimParameters: true);
            return (record, [made]);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static (BrepRecord Body, ImmutableArray<BrepFaceId> Faces)? TryRoundOrdinaryWholeBox(BrepRecord body,
        ReadOnlySpan<BrepEdgeRound> rounds, double tolerance, CancellationToken cancellationToken, out BrepRoundTooSmallRefusal? refusal)
    {
        refusal = null;
        var radius = rounds[0].Radius;
        foreach (var round in rounds[1..])
            if (round.Radius != radius)
                return null;

        var source = BrepConverter.ToKernel(body, validateTopology: true);
        if (!ExactRoundBuilder.TryRoundSelectedBoxEdges(source, rounds, out var result, out refusal, tolerance, cancellationToken))
            return null;
        cancellationToken.ThrowIfCancellationRequested();

        body.ValidateTopology(requireMatchingTrimParameters: true);
        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var faces = ImmutableArray.CreateBuilder<BrepFaceId>(20);
        var cylinders = 0;
        var corners = 0;
        for (var i = 0; i < record.Faces.Length; i++)
        {
            if (record.Faces[i].SurfaceLabel is CylinderSurfaceRecord)
                cylinders++;
            else if (record.Faces[i].SurfaceLabel is BallPatchSurfaceRecord)
                corners++;
            else
                continue;
            faces.Add(new(i));
        }

        return cylinders == 12 && corners == 8 ? (record, faces.MoveToImmutable()) : null;
    }
}
