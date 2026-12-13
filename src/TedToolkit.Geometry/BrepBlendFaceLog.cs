// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_executive/session/blend_face_log.rs and blend/definition_check.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The operation that constructed a recorded face.</summary>
public enum BrepBlendFaceKind
{
    /// <summary>A round built from its exact analytic class.</summary>
    ExactRound = 2,
    /// <summary>A linear-section chamfer.</summary>
    Chamfer = 3,
}

/// <summary>A face created during a blend operation, identified in the resulting solid.</summary>
public readonly record struct BrepMadeBlendFace(BrepFaceId Face, BrepBlendFaceKind Kind);

/// <summary>Records the faces made by successful blend operations for which this log was supplied.</summary>
public sealed class BrepBlendFaceLog
{
    private readonly object _gate = new();
    private ImmutableList<ImmutableArray<BrepMadeBlendFace>> _sessions = [];

    /// <summary>Gets a snapshot of all completed sessions. Each lists its faces in target face order.</summary>
    public ImmutableList<ImmutableArray<BrepMadeBlendFace>> Sessions
    {
        get { lock (_gate) return _sessions; }
    }

    /// <summary>Gets the most recently recorded session, or an empty array before the first success.</summary>
    public ImmutableArray<BrepMadeBlendFace> Last
    {
        get
        {
            var sessions = Sessions;
            return sessions.IsEmpty ? [] : sessions[^1];
        }
    }

    internal void Commit(ImmutableArray<BrepMadeBlendFace> faces)
    {
        lock (_gate)
            _sessions = _sessions.Add(faces);
    }
}

public static partial class ExactRoundBuilder
{
    /// <summary>Inserts a circular chamfer and records its resulting face in the supplied log on success.</summary>
    public static bool TryInsertCircularChamfer(Brep body, BrepEdgeId edge, BrepFaceId firstSupport, ChamferSize size,
        BrepBlendFaceLog? log, [NotNullWhen(true)] out Brep? chamfered, out BrepFaceId chamferFace, double tolerance = 1e-6)
    {
        if (!TryInsertCircularChamfer(body, edge, firstSupport, size, out chamfered, out chamferFace, tolerance))
            return false;
        log?.Commit([new(chamferFace, BrepBlendFaceKind.Chamfer)]);
        return true;
    }
}
