// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend_running_out, cut_running_out and fill_running_out in solidcore-ops/src/blend.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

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
    /// <remarks>Each guide must admit a curved-end run-out plan. The guides are planned on the
    /// source and applied in order. Each concave guide uses the first qualifying prismatic backing
    /// clipped from the current body. If none qualifies or constructing its fill raises a recoverable
    /// error, the operation finds the adjacent faces on the current body and moves them independently.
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

    private static bool TryBlendRunOutCore(BrepRecord body, Brep? source, ReadOnlySpan<BrepEdgeId> edges, BrepBlendRunOutKind kind,
        ReadOnlySpan<double> sizes, [NotNullWhen(true)] out BrepRecord? result, out ImmutableArray<BrepFaceId> createdFaces,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        result = null;
        createdFaces = [];
        var current = source ?? BrepConverter.ToKernel(body, validateTopology: true);
        if (!IsSingleRunOutSolid(current) ||
            !current.TryPlanBlendRunOut(edges, kind, sizes, out var plans, cancellationToken))
            return false;

        try
        {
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
