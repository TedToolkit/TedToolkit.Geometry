// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the scene face boundary in solidcore-tess/src/ray.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tess;

internal enum BrepRayFaceStatus
{
    Qualified,
    Refused,
    WorkExhausted,
    Allocation,
    InvalidRay,
}

internal enum BrepRayFaceOutcome
{
    Unresolved,
    Miss,
    Unique,
    Multiple,
}

internal readonly record struct BrepRayFaceProof(BrepRayFaceOutcome Outcome, BrepRaySceneInterval Depth = default);

internal interface IBrepRaySceneFaceSource
{
    // A refusal to bound the authored surface leaves the face possible over the whole query range.
    BrepRayFaceStatus ReadBounds(BrepRecord record, BrepFaceId face, ref ulong work, out BrepRaySceneBounds bounds);

    // Preparation is independent of the ray. Record-local unsupported geometry is Refused.
    // Repeating a preparation with less work must debit the same prefix and stop before overspending.
    BrepRayFaceStatus Prepare(BrepRecord record, BrepFaceId face, ref ulong work, out IBrepPreparedRaySceneFace? prepared);
}

internal interface IBrepPreparedRaySceneFace
{
    // This receives the original caller range. Unique requires one certified material witness
    // and excludes every other root in that range. Multiple proves at least two distinct hits.
    BrepRayFaceStatus Prove(Point3d origin, Vector3d direction, BrepRaySceneInterval depth, ref ulong work,
        out BrepRayFaceProof proof);
}

internal static class BrepRaySceneWork
{
    internal static bool TrySpend(ref ulong work, ulong cost)
    {
        if (work < cost)
            return false;

        work -= cost;
        return true;
    }
}
