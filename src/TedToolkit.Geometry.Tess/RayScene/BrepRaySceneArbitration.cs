// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/ray.rs::Scene and choose.

using System.Diagnostics.CodeAnalysis;
using System.Numerics;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal sealed class BrepRaySceneArbitration<TOwner> where TOwner : struct
{
    internal const int MaximumFaces = 8192;
    internal const int MaximumContextRecords = 64;
    // In Rust 1.99.1, ray.rs::Candidate is Freeze and occupies 32 bytes on x64.
    // Its general small sort preserves equal depths through 32 entries (48 * 32 <= 4096).
    private const int InsertionSortSize = 32;

    private enum TargetKind { Owned, Foreign, Context }

    private readonly record struct Target(TargetKind Kind, TOwner Owner = default);
    private sealed record CachedPreparation(IBrepPreparedRaySceneFace? Face, ulong Cost);

    private struct FaceEntry(int record, BrepFaceId face, Target target, BrepRaySceneBounds? bounds)
    {
        internal readonly int Record = record;
        internal readonly BrepFaceId Face = face;
        internal readonly Target Target = target;
        internal readonly BrepRaySceneBounds? Bounds = bounds;
        internal CachedPreparation? Cache;
    }

    private struct Candidate(int face, BrepRaySceneInterval depth)
    {
        internal readonly int Face = face;
        internal BrepRaySceneInterval Depth = depth;
        internal bool Possible = true;
    }

    private static readonly IComparer<Candidate> CandidateOrder =
        Comparer<Candidate>.Create(static (left, right) => CompareDepth(left.Depth.Lower, right.Depth.Lower));

    private readonly BrepRecord[] _records;
    private readonly FaceEntry[] _faces;
    private readonly IBrepRaySceneFaceSource _source;

    private BrepRaySceneArbitration(BrepRecord[] records, FaceEntry[] faces, IBrepRaySceneFaceSource source) =>
        (_records, _faces, _source) = (records, faces, source);

    internal static bool TryPrepare(BrepRecord edited, ReadOnlySpan<TOwner?> owners, ReadOnlySpan<BrepRecord> context,
        IBrepRaySceneFaceSource source, ref ulong work, [NotNullWhen(true)] out BrepRaySceneArbitration<TOwner>? scene,
        out BrepRaySceneError error)
    {
        ArgumentNullException.ThrowIfNull(edited);
        ArgumentNullException.ThrowIfNull(source);
        scene = null;
        var editedCount = FaceCount(edited);
        if (editedCount != owners.Length)
        {
            error = BrepRaySceneError.InvalidOwnerMap;
            return false;
        }
        if (context.Length > MaximumContextRecords)
        {
            error = BrepRaySceneError.GeometryBudget;
            return false;
        }

        long count = editedCount;
        foreach (var record in context)
        {
            ArgumentNullException.ThrowIfNull(record);
            count += FaceCount(record);
        }
        if (count > MaximumFaces)
        {
            error = BrepRaySceneError.GeometryBudget;
            return false;
        }
        if (!BrepRaySceneWork.TrySpend(ref work, (ulong)count))
        {
            error = BrepRaySceneError.ProofWorkExhausted;
            return false;
        }

        try
        {
            var faces = new FaceEntry[(int)count];
            var written = 0;
            for (var index = 0; index < editedCount; index++)
            {
                var target = owners[index] is { } owner ? new Target(TargetKind.Owned, owner) : new(TargetKind.Foreign);
                if (!TryReadFace(source, edited, 0, new(index), target, ref work, out faces[written++], out error))
                    return false;
            }
            for (var recordIndex = 0; recordIndex < context.Length; recordIndex++)
            {
                var record = context[recordIndex];
                var recordCount = FaceCount(record);
                for (var index = 0; index < recordCount; index++)
                    if (!TryReadFace(source, record, recordIndex + 1, new(index), new(TargetKind.Context), ref work,
                            out faces[written++], out error))
                        return false;
            }

            var records = new BrepRecord[1 + context.Length];
            records[0] = edited;
            context.CopyTo(records.AsSpan(1));
            scene = new(records, faces, source);
            error = BrepRaySceneError.None;
            return true;
        }
        catch (OutOfMemoryException)
        {
            error = BrepRaySceneError.ProofAllocation;
            return false;
        }
    }

    internal bool TryFront(Point3d origin, Vector3d direction, double depthStart, double depthEnd, ref ulong work,
        out BrepRaySceneResult<TOwner> result, out BrepRaySceneError error)
    {
        result = default;
        if (!origin.IsFinite || !direction.IsFinite || direction.X == 0 && direction.Y == 0 && direction.Z == 0 ||
            !double.IsFinite(depthStart) || !double.IsFinite(depthEnd) || depthStart < 0 || depthStart >= depthEnd)
        {
            error = BrepRaySceneError.InvalidRay;
            return false;
        }

        var depth = new BrepRaySceneInterval(depthStart, depthEnd);
        error = BrepRaySceneError.ProofWorkExhausted;
        try
        {
            var candidates = new Candidate[_faces.Length];
            var count = 0;
            for (var index = 0; index < _faces.Length; index++)
            {
                if (!BrepRaySceneWork.TrySpend(ref work, 8))
                    return false;

                var band = depth;
                if (_faces[index].Bounds is { } bounds && !bounds.TryIntersect(origin, direction, depth, out band))
                    continue;
                candidates[count++] = new(index, band);
            }

            var sortCost = count == 0 ? 0UL : (ulong)count * (ulong)(BitOperations.Log2((uint)count) + 2);
            if (!BrepRaySceneWork.TrySpend(ref work, sortCost))
                return false;
            SortCandidates(candidates, count);

            Target? best = null;
            var upper = double.PositiveInfinity;
            for (var index = 0; index < count; index++)
            {
                if (!BrepRaySceneWork.TrySpend(ref work, 1))
                    return false;

                ref var candidate = ref candidates[index];
                if (best.HasValue && upper < candidate.Depth.Lower)
                    break;
                if (!TryGetPrepared(ref _faces[candidate.Face], ref work, out var prepared, out var preparationError))
                {
                    error = preparationError;
                    return false;
                }
                if (prepared is null)
                    continue;

                var status = prepared.Prove(origin, direction, depth, ref work, out var proof);
                if (ReadFatalError(status) is { } proofError)
                {
                    error = proofError;
                    return false;
                }
                if (status == BrepRayFaceStatus.Refused)
                    continue;

                var witness = candidate.Depth;
                switch (proof.Outcome)
                {
                    case BrepRayFaceOutcome.Miss:
                        candidate.Possible = false;
                        continue;
                    case BrepRayFaceOutcome.Unique:
                        if (!proof.Depth.IsFiniteOrdered || !candidate.Depth.TryIntersect(proof.Depth, out witness))
                            continue;
                        break;
                    case BrepRayFaceOutcome.Multiple:
                        break;
                    default:
                        continue;
                }

                candidate.Depth = witness;
                if (!best.HasValue || witness.Upper < upper)
                {
                    best = _faces[candidate.Face].Target;
                    upper = witness.Upper;
                }
            }

            if (!BrepRaySceneWork.TrySpend(ref work, (ulong)count))
                return false;

            result = Arbitrate(candidates.AsSpan(0, count), best, upper);
            error = BrepRaySceneError.None;
            return true;
        }
        catch (OutOfMemoryException)
        {
            error = BrepRaySceneError.ProofAllocation;
            return false;
        }
    }

    private BrepRaySceneResult<TOwner> Arbitrate(ReadOnlySpan<Candidate> candidates, Target? best, double upper)
    {
        var lower = upper;
        foreach (ref readonly var candidate in candidates)
        {
            if (!candidate.Possible)
                continue;
            if (best is not { } target)
                return new(BrepRaySceneOutcome.Unresolved);

            if (_faces[candidate.Face].Target == target)
                lower = Math.Min(lower, candidate.Depth.Lower);
            else if (candidate.Depth.Lower <= upper)
                return new(BrepRaySceneOutcome.Unresolved);
        }

        var depth = new BrepRaySceneInterval(lower, upper);
        return best switch
        {
            { Kind: TargetKind.Owned } target => new(BrepRaySceneOutcome.Hit, target.Owner, depth),
            { Kind: TargetKind.Foreign } => new(BrepRaySceneOutcome.Foreign, Depth: depth),
            { Kind: TargetKind.Context } => new(BrepRaySceneOutcome.Occluded, Depth: depth),
            _ => new(BrepRaySceneOutcome.Miss),
        };
    }

    private bool TryGetPrepared(ref FaceEntry entry, ref ulong work, out IBrepPreparedRaySceneFace? prepared,
        out BrepRaySceneError error)
    {
        var cached = Volatile.Read(ref entry.Cache);
        if (cached is not null && BrepRaySceneWork.TrySpend(ref work, cached.Cost))
        {
            prepared = cached.Face;
            error = BrepRaySceneError.None;
            return true;
        }

        var before = work;
        var status = _source.Prepare(_records[entry.Record], entry.Face, ref work, out var freshFace);
        if (ReadFatalError(status) is { } fatal)
        {
            prepared = null;
            error = fatal;
            return false;
        }

        var cost = before >= work ? before - work : 0;
        var fresh = new CachedPreparation(status == BrepRayFaceStatus.Qualified ? freshFace : null, cost);
        prepared = (Interlocked.CompareExchange(ref entry.Cache, fresh, null) ?? fresh).Face;
        error = BrepRaySceneError.None;
        return true;
    }

    private static bool TryReadFace(IBrepRaySceneFaceSource source, BrepRecord record, int recordIndex, BrepFaceId face,
        Target target, ref ulong work, out FaceEntry entry, out BrepRaySceneError error)
    {
        var status = source.ReadBounds(record, face, ref work, out var bounds);
        if (ReadFatalError(status) is { } fatal)
        {
            entry = default;
            error = fatal;
            return false;
        }

        entry = new(recordIndex, face, target, status == BrepRayFaceStatus.Qualified && bounds.IsFiniteOrdered ? bounds : null);
        error = BrepRaySceneError.None;
        return true;
    }

    private static int FaceCount(BrepRecord record) => record.Faces.IsDefault ? 0 : record.Faces.Length;

    private static BrepRaySceneError? ReadFatalError(BrepRayFaceStatus status) => status switch
    {
        BrepRayFaceStatus.WorkExhausted => BrepRaySceneError.ProofWorkExhausted,
        BrepRayFaceStatus.Allocation => BrepRaySceneError.ProofAllocation,
        BrepRayFaceStatus.InvalidRay => BrepRaySceneError.ProofInvalidRay,
        _ => null,
    };

    private static void SortCandidates(Candidate[] candidates, int count)
    {
        if (count > InsertionSortSize)
        {
            // The pinned sort leaves a nondecreasing run intact. Permuting ties here can
            // change how much work remains when a later face cannot finish preparing.
            for (var index = 1; index < count; index++)
            {
                if (CompareDepth(candidates[index].Depth.Lower, candidates[index - 1].Depth.Lower) >= 0)
                    continue;
                Array.Sort(candidates, 0, count, CandidateOrder);
                break;
            }
            return;
        }
        for (var index = 1; index < count; index++)
        {
            var item = candidates[index];
            var slot = index;
            while (slot > 0 && CompareDepth(item.Depth.Lower, candidates[slot - 1].Depth.Lower) < 0)
            {
                candidates[slot] = candidates[slot - 1];
                slot--;
            }
            candidates[slot] = item;
        }
    }

    private static int CompareDepth(double first, double second) => TotalKey(first).CompareTo(TotalKey(second));

    private static long TotalKey(double value)
    {
        var bits = BitConverter.DoubleToInt64Bits(value);
        return bits ^ ((bits >> 63) & long.MaxValue);
    }
}
