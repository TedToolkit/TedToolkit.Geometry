// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend_running_out, cut_running_out and fill_running_out in solidcore-ops/src/blend.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Represents a proved common retry distance for separate chamfer ends at qualifying openings.</summary>
/// <param name="Edge">The limiting selected edge ID in the input record.</param>
/// <param name="EdgeMidpoint">The midpoint of the original edge interval, in model units.</param>
/// <param name="RetrySetback">The exact common distance along each support, verified on the same input record.</param>
public readonly record struct BrepSeparateEndChamferFitRefusal(BrepEdgeId Edge, Coordinate3 EdgeMidpoint, double RetrySetback);

public static partial class BrepOperations
{
    /// <summary>Tries to carry straight-edge blends past their guides' ends through a portable solid.</summary>
    /// <param name="body">The source B-rep with a single manifold material region, in model units.</param>
    /// <param name="edges">The guide edge IDs in the source record, in application order.</param>
    /// <param name="kind">The blend family shared by the guides.</param>
    /// <param name="sizes">One positive chamfer setback or round radius per guide.</param>
    /// <param name="result">The completed, geometrically validated B-rep when every guide is applied.</param>
    /// <param name="createdFaces">The output face IDs at the plans' blend witnesses, in record order.</param>
    /// <param name="cancellationToken">Cancels planning and solid construction.</param>
    /// <returns>True when the complete run-out was constructed. A refusal gives a null result and an empty face list.</returns>
    /// <remarks>For an independent run-out each guide needs a curved end. The guides are planned on the
    /// source and applied in order. Each concave guide uses the first qualifying prismatic backing
    /// clipped from the current body. If none qualifies or constructing its fill raises a recoverable
    /// error, the operation finds the adjacent faces on the current body and moves them independently.
    /// Two equal concave chamfers at a qualifying placed through opening can close on the original planar end faces.
    /// Two independent cardinal opening pairs can take four equal rounds or chamfers when both sweeps are separated.
    /// Two equal concave sections on a qualifying solid post foot can meet at their common mitre.
    /// Three qualifying tangent guides can carry equal chamfers to their original single-branch cusp.
    /// The result must be a single manifold material region with the expected material changes and blend faces.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentException">The source record cannot be converted into a valid B-rep.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A guide edge ID is outside the source record.</exception>
    /// <exception cref="ArithmeticException">The source conversion or planning requires unsupported coordinate precision.</exception>
    /// <exception cref="NotSupportedException">The source record has an unsupported geometry representation.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryBlendRunOut(BrepRecord body, ReadOnlySpan<BrepEdgeId> edges, BrepBlendRunOutKind kind,
        ReadOnlySpan<double> sizes, [NotNullWhen(true)] out BrepRecord? result, out ImmutableArray<BrepFaceId> createdFaces,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        return TryBlendRunOutCore(body, null, edges, kind, sizes, out result, out createdFaces, cancellationToken);
    }

    /// <summary>Tries to carry a blend through a portable solid and optionally reports a proved chamfer retry.</summary>
    /// <param name="body">The source B-rep with a single manifold material region, in model units.</param>
    /// <param name="edges">The guide edge IDs in the source record, in application order.</param>
    /// <param name="kind">The blend family shared by the guides.</param>
    /// <param name="sizes">One positive chamfer setback or round radius per guide.</param>
    /// <param name="result">The completed, geometrically validated B-rep when every guide is applied.</param>
    /// <param name="createdFaces">The output blend face IDs.</param>
    /// <param name="refusal">The verified common retry setback for a limiting opening support. This is null on success and on unproved refusals.</param>
    /// <param name="cancellationToken">Cancels planning, construction and retry verification.</param>
    /// <returns>True when the complete run-out was constructed. A refusal gives a null result and an empty face list.</returns>
    public static bool TryBlendRunOutWithRefusal(BrepRecord body, ReadOnlySpan<BrepEdgeId> edges, BrepBlendRunOutKind kind,
        ReadOnlySpan<double> sizes, [NotNullWhen(true)] out BrepRecord? result, out ImmutableArray<BrepFaceId> createdFaces,
        out BrepSeparateEndChamferFitRefusal? refusal, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        return TryBlendRunOutCore(body, null, edges, kind, sizes, out result, out createdFaces, readChamferFit: true, out refusal,
            cancellationToken);
    }

    private static bool TryBlendRunOutCore(BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeId> edges, BrepBlendRunOutKind kind,
        ReadOnlySpan<double> sizes, [NotNullWhen(true)] out BrepRecord? result, out ImmutableArray<BrepFaceId> createdFaces,
        CancellationToken cancellationToken) =>
        TryBlendRunOutCore(body, source, edges, kind, sizes, out result, out createdFaces, readChamferFit: false, out _, cancellationToken);

    private static bool TryBlendRunOutCore(BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeId> edges, BrepBlendRunOutKind kind,
        ReadOnlySpan<double> sizes, [NotNullWhen(true)] out BrepRecord? result, out ImmutableArray<BrepFaceId> createdFaces,
        bool readChamferFit, out BrepSeparateEndChamferFitRefusal? refusal, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        result = null;
        createdFaces = [];
        refusal = null;
        var current = source ?? BrepConverter.ToKernel(body, validateTopology: true);
        if (!IsSingleRunOutSolid(current))
            return false;
        var planned = current.TryPlanBlendRunOut(edges, kind, sizes, out var plans, cancellationToken);

        try
        {
            if (!planned && kind == BrepBlendRunOutKind.Chamfer && edges is [var landA, var landB] &&
                sizes is [var landWidth, var otherWidth] && landWidth == otherWidth &&
                current.TryBuildOpposingPocketChamfers(landA, landB, landWidth, cancellationToken, out var land, out var bevels) &&
                TryValidatePostFootRoundRecord(land, cancellationToken, out var landRecord))
            {
                result = landRecord;
                createdFaces = [.. bevels];
                return true;
            }
            if ((current.Faces.Length, current.Edges.Length, current.Vertices.Length, current.Loops.Length) == (5, 9, 6, 5) &&
                edges is [var notchGuide] && sizes is [var notchSize] && kind is BrepBlendRunOutKind.Round or BrepBlendRunOutKind.Chamfer &&
                ExactRoundBuilder.TryInsertCylinderNotchBlend(current, notchGuide, notchSize, kind == BrepBlendRunOutKind.Chamfer,
                    Math.Min(1e-8, current.Tolerance / 20), cancellationToken, out var notch, out var notchFace) &&
                TryValidatePostFootRoundRecord(notch, cancellationToken, out var publishedNotch))
            {
                result = publishedNotch;
                createdFaces = [notchFace];
                return true;
            }

            if (!planned && kind == BrepBlendRunOutKind.Round && edges is [var shaftGuide] && sizes is [var shaftRadius] &&
                (current.Faces.Length, current.Edges.Length, current.Vertices.Length, current.Loops.Length) == (4, 6, 4, 4) &&
                ExactRoundBuilder.TryRoundOpenShaftFlatEnd(current, shaftGuide, shaftRadius, Math.Min(1e-8, current.Tolerance / 20),
                    out var shaft, out var shaftFace, cancellationToken) &&
                TryValidatePostFootRoundRecord(shaft, cancellationToken, out var publishedShaft))
            {
                result = publishedShaft;
                createdFaces = [shaftFace];
                return true;
            }

            if (!planned && kind == BrepBlendRunOutKind.Round && edges.Length == 3 &&
                sizes is [var underRadius, var underMiddle, var underLast] && underRadius == underMiddle && underRadius == underLast &&
                ExactRoundBuilder.TryRoundUnderBoxCorner(current, edges, underRadius, Math.Min(1e-8, current.Tolerance / 20),
                    cancellationToken, out var underCorner, out var underCornerFaces) &&
                TryValidatePostFootRoundRecord(underCorner, cancellationToken, out var publishedUnderCorner))
            {
                result = publishedUnderCorner;
                createdFaces = [.. underCornerFaces.OrderBy(face => face.Index)];
                return true;
            }

            if (!planned)
            {
                var tolerance = Math.Min(5e-7, current.Tolerance / 20);
                if (kind == BrepBlendRunOutKind.Round && edges.Length == 5 && sizes.Length == 5 &&
                    (current.Faces.Length, current.Edges.Length, current.Vertices.Length, current.Loops.Length) == (7, 15, 10, 7))
                {
                    ReadOnlySpan<BrepEdgeRound> rounds = [new(edges[0], sizes[0]), new(edges[1], sizes[1]),
                        new(edges[2], sizes[2]), new(edges[3], sizes[3]), new(edges[4], sizes[4])];
                    if (ExactRoundBuilder.TryRoundShortArcTopPerimeter(current, rounds, Math.Min(1e-8, tolerance), cancellationToken,
                            out var shortArc, out var shortArcFaces) &&
                        TryValidatePostFootRoundRecord(shortArc, cancellationToken, out var publishedShortArc))
                    {
                        result = publishedShortArc;
                        createdFaces = [.. shortArcFaces];
                        return true;
                    }
                }
                if (kind == BrepBlendRunOutKind.Chamfer && edges.Length == 3 &&
                    sizes is [var single, var middle, var last] && single == middle && middle == last &&
                    ExactRoundBuilder.TryInsertTangentCuspChamferChain(current, edges, single, Math.Min(1e-8, tolerance), cancellationToken,
                        out var cusp, out var cuspFaces) && TryValidatePostFootRoundRecord(cusp, cancellationToken, out var publishedCusp))
                {
                    result = publishedCusp;
                    createdFaces = [.. cuspFaces];
                    return true;
                }
                if (edges.Length == 4 && sizes.Length == 4)
                {
                    ReadOnlySpan<BrepEdgeRound> rounds =
                        [new(edges[0], sizes[0]), new(edges[1], sizes[1]), new(edges[2], sizes[2]), new(edges[3], sizes[3])];
                    if (!current.TryAssembleIndependentPostFootEnds(rounds, kind, tolerance, cancellationToken,
                            out var joined, out var added))
                    {
                        if (readChamferFit && kind == BrepBlendRunOutKind.Chamfer &&
                            current.TryProveIndependentPostFootFit(rounds, kind, tolerance, cancellationToken, out var rejoined, out var limit) &&
                            TryValidatePostFootRoundRecord(rejoined, cancellationToken, out _))
                        {
                            var site = limit.EdgeMidpoint;
                            refusal = new(limit.Edge, new(site.X, site.Y, site.Z), limit.FitSize);
                        }
                        return false;
                    }
                    if (!TryValidatePostFootRoundRecord(joined, cancellationToken, out var validated))
                        return false;
                    result = validated;
                    createdFaces = [.. added];
                    return true;
                }
                if (edges is not [var first, var second] ||
                    sizes is not [var setback, var other] || setback != other)
                    return false;
                var a = new BrepEdgeRound(first, setback);
                var b = new BrepEdgeRound(second, other);
                Brep? blended = null;
                BrepFaceId[] made;
                if (!(kind == BrepBlendRunOutKind.Chamfer &&
                        current.TryAssemblePostFootSeparateChamfers(a, b, tolerance, cancellationToken, out blended, out made)) &&
                    !current.TryAssemblePostFootMitre(a, b, kind, tolerance, cancellationToken, out blended, out made))
                {
                    if (kind == BrepBlendRunOutKind.Chamfer && readChamferFit &&
                        current.TryProvePostFootChamferFit(a, b, tolerance, cancellationToken, out var retry, out var fit) &&
                        TryValidatePostFootRoundRecord(retry, cancellationToken, out _))
                    {
                        var point = fit.EdgeMidpoint;
                        refusal = new(fit.Edge, new(point.X, point.Y, point.Z), fit.RetrySetback);
                    }
                    return false;
                }
                if (blended is null || !TryValidatePostFootRoundRecord(blended, cancellationToken, out var portable))
                    return false;
                result = portable;
                createdFaces = [.. made];
                return true;
            }

            foreach (var plan in plans)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var applied = plan.IsConcave ? FillRunOut(current, plan, cancellationToken) :
                    CutRunOut(current, plan, cancellationToken);
                if (applied is null)
                    return false;
                current = applied;
            }

            if (!IsSingleRunOutSolid(current) ||
                !current.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;
            foreach (var plan in plans)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!RunOutWitnessMatchesRegion(current, plan.Inside, isVoid: !plan.IsConcave))
                    return false;
            }

            var faces = ImmutableArray.CreateBuilder<BrepFaceId>();
            var witnessed = new bool[plans.Length];
            for (var i = 0; i < current.Faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                var holdsWitness = false;
                for (var j = 0; j < plans.Length; j++)
                {
                    var plan = plans[j];
                    if (!current.TryGetFaceParametersAtPoint(id, plan.FacePoint, plan.Tolerance, out _))
                        continue;
                    if (plan.IsConcave && witnessed[j])
                        return false;
                    witnessed[j] = holdsWitness = true;
                }
                if (holdsWitness)
                    faces.Add(id);
            }
            if (witnessed.Any(found => !found))
                return false;

            var exported = BrepConverter.ToRecordWithRadialUses(current);
            exported.ValidateTopology();
            var exportedFaces = faces.ToImmutable();
            cancellationToken.ThrowIfCancellationRequested();
            createdFaces = exportedFaces;
            result = exported;
            return true;
        }
        catch (Exception exception) when (IsRunOutConstructionRefusal(exception))
        {
            return false;
        }
    }

    private static Brep CreateRunOutPrism(BrepBlendRunOutPlan plan)
    {
        var loop = plan.Section switch
        {
            BrepBlendRunOutSection.Triangle triangle => ReadRunOutPolygon([default, triangle.FirstContact, triangle.SecondContact]),
            BrepBlendRunOutSection.Round round => new PlanarProfileLoop([
                new ProfileArc(round.Center, round.Radius, round.StartRadians, round.SweepRadians),
                new ProfileLine(round.SecondContact, round.BehindSecond),
                new ProfileLine(round.BehindSecond, round.BehindCorner),
                new ProfileLine(round.BehindCorner, round.BehindFirst),
                new ProfileLine(round.BehindFirst, round.FirstContact),
            ]),
            _ => throw new NotSupportedException("A run-out requires a chamfer or round section."),
        };
        return BrepPrimitives.CreateProfilePrism(new(loop), plan.Frame, plan.From, plan.To);
    }

    private static Brep? CutRunOut(Brep body, BrepBlendRunOutPlan plan, CancellationToken cancellationToken)
    {
        var tool = CreateRunOutPrism(plan);
        var selected = Brep.Boolean(body, tool, BrepBooleanOperation.Intersection, cancellationToken: cancellationToken);
        var applied = false;
        foreach (var piece in ReadRunOutPieces(selected, plan, cancellationToken))
        {
            cancellationToken.ThrowIfCancellationRequested();
            body = Brep.Boolean(body, piece, BrepBooleanOperation.Difference, cancellationToken: cancellationToken);
            if (body.GetMaterialCensus().SolidCount != 1)
                return null;
            applied = true;
        }
        return applied ? body : null;
    }

    private static Brep? FillRunOut(Brep body, BrepBlendRunOutPlan plan, CancellationToken cancellationToken)
    {
        if (!RunOutWitnessMatchesRegion(body, plan.Inside, isVoid: true))
            return null;

        var prism = CreateRunOutPrism(plan);
        var selected = ReadRunOutFill(body, prism, plan, cancellationToken);
        if (selected is null)
            return null;

        var applied = false;
        foreach (var piece in ReadRunOutPieces(selected, plan, cancellationToken))
        {
            cancellationToken.ThrowIfCancellationRequested();
            body = Brep.Boolean(body, piece, BrepBooleanOperation.Union, cancellationToken: cancellationToken);
            if (body.GetMaterialCensus().SolidCount == 0)
                return null;
            applied = true;
        }
        return applied ? body : null;
    }

    private static Brep? ReadRunOutFill(Brep body, Brep prism, BrepBlendRunOutPlan plan, CancellationToken cancellationToken)
    {
        foreach (var slab in plan.GetBackingSlabs())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var clipped = TryClipBackingSlab(body, slab, cancellationToken);
            if (clipped is null)
                continue;

            try
            {
                // The first proved backing determines the extension. A successful empty clip also ends this path.
                return Brep.Boolean(prism, clipped.Translate(slab.Shift), BrepBooleanOperation.Intersection,
                    cancellationToken: cancellationToken);
            }
            catch (Exception error) when (IsRunOutConstructionRefusal(error))
            {
                break;
            }
        }
        return FillRunOutWithMovedFaces(body, prism, plan, cancellationToken);
    }

    private static Brep? FillRunOutWithMovedFaces(Brep body, Brep prism, BrepBlendRunOutPlan plan,
        CancellationToken cancellationToken)
    {
        Brep? fill = null;
        foreach (var back in new[] { plan.FirstBack, plan.SecondBack })
        {
            cancellationToken.ThrowIfCancellationRequested();
            var moved = OffsetRunOutFaceAt(body, back, plan, cancellationToken);
            if (moved is null)
                continue;

            var within = Brep.Boolean(prism, moved, BrepBooleanOperation.Intersection, cancellationToken: cancellationToken);
            if (within.GetMaterialCensus().SolidCount == 0)
                continue;
            fill = fill is null ? within :
                Brep.Boolean(fill, within, BrepBooleanOperation.Union, cancellationToken: cancellationToken);
        }
        return fill;
    }

    private static Brep? OffsetRunOutFaceAt(Brep body, Point3d back, BrepBlendRunOutPlan plan,
        CancellationToken cancellationToken)
    {
        for (var i = 0; i < body.Faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = new BrepFaceId(i);
            if (!body.TryGetFaceParametersAtPoint(face, back, plan.Tolerance, out _))
                continue;

            try
            {
                return body.OffsetFaces([face], plan.Reach, cancellationToken: cancellationToken);
            }
            catch (Exception error) when (IsRunOutConstructionRefusal(error))
            {
                // An unsupported move contributes no fill at this back. The other back is independent.
                return null;
            }
        }
        return null;
    }

    private static Brep? TryClipBackingSlab(Brep body, BrepBlendBackingSlab slab, CancellationToken cancellationToken)
    {
        try
        {
            var (a, c) = (slab.Rectangle.Min, slab.Rectangle.Max);
            Point2d b = new(c.X, a.Y), d = new(a.X, c.Y);
            var level = slab.Levels;
            var tool = BrepPrimitives.CreateProfilePrism(new(ReadRunOutPolygon([a, b, c, d])), slab.Frame, level.Min, level.Max);
            var clipped = Brep.Boolean(body, tool, BrepBooleanOperation.Intersection, cancellationToken: cancellationToken);
            return clipped.GetMaterialCensus().SolidCount != 0 &&
                clipped.IsBlendBackingSlabPrismatic(slab.Frame, level.Min, level.Max, cancellationToken) ? clipped : null;
        }
        catch (Exception error) when (IsRunOutConstructionRefusal(error))
        {
            return null;
        }
    }

    private static IEnumerable<Brep> ReadRunOutPieces(Brep selected, BrepBlendRunOutPlan plan, CancellationToken cancellationToken)
    {
        if (selected.GetMaterialCensus().SolidCount == 0)
            yield break;
        var record = BrepConverter.ToRecord(selected);
        foreach (var index in record.GetMaterialRegionIndices())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = BrepConverter.ToKernel(record.ExtractMaterialRegions([index]).Record, validateTopology: true);
            if (RunOutWitnessMatchesRegion(piece, plan.Inside, isVoid: false))
                yield return piece;
        }
    }

    private static bool IsSingleRunOutSolid(Brep body) => body.GetMaterialCensus().SolidCount == 1 && body.IsManifoldSolid;

    private static bool RunOutWitnessMatchesRegion(Brep body, Point3d point, bool isVoid)
    {
        var zone = body.Tolerance;
        // Boundary contacts leave Region unset, so only a resolved material or void region qualifies.
        var witness = body.ClassifyPoint(point, tolerance: zone, bodyTolerance: zone);
        return witness.Region is { } region && body.GetRegion(region).IsVoid == isVoid;
    }

    private static PlanarProfileLoop ReadRunOutPolygon(ReadOnlySpan<Point2d> points)
    {
        var lines = ImmutableArray.CreateBuilder<PlanarProfileSegment>(points.Length);
        for (var i = 0; i < points.Length; i++)
            lines.Add(new ProfileLine(points[i], points[(i + 1) % points.Length]));
        return new(lines.MoveToImmutable());
    }

    private static bool IsRunOutConstructionRefusal(Exception error) =>
        error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException;
}
