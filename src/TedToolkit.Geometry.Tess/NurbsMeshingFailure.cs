// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs-grid-mesh/src/error.rs.

namespace TedToolkit.Geometry.Tess;

/// <summary>Why a trimmed spline face could not be meshed.</summary>
public enum NurbsMeshingFailureKind
{
    /// <summary>The grid settings are outside their supported range.</summary>
    InvalidOptions,
    /// <summary>No boundary has at least three samples after removing a repeated closing sample.</summary>
    NoBoundaryLoops,
    /// <summary>A loop is missing or has a nonfinite or out-of-domain sample.</summary>
    InvalidBoundary,
    /// <summary>A boundary loop has insufficient parameter extent to cross a grid line.</summary>
    LoopInsideCell,
    /// <summary>Trim chains cannot be joined into closed polygons inside a grid cell.</summary>
    OpenCell,
    /// <summary>The initial or trimmed grid exceeds the supported size.</summary>
    GridLimit,
    /// <summary>A surface sample cannot be evaluated in finite arithmetic.</summary>
    SurfaceEvaluation
}

/// <summary>A failed attempt to mesh a trimmed spline face.</summary>
/// <param name="Kind">The reason the mesh could not be constructed.</param>
/// <param name="Message">A description of the failed check.</param>
/// <param name="Cell">The zero-based U and V cell indices for an open cell, when available.</param>
public sealed record NurbsMeshingFailure(NurbsMeshingFailureKind Kind, string Message, (int U, int V)? Cell = null);

internal sealed class NurbsTrimRefusal(NurbsMeshingFailureKind kind, Exception cause, (int U, int V)? cell = null)
    : Exception(cause.Message, cause)
{
    internal NurbsMeshingFailure Failure { get; } = new(kind, cause.Message, cell);
    internal Exception Cause { get; } = cause;
}
