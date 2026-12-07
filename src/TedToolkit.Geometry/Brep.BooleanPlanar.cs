// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the planar branches of boolean/merge/p3.rs and primitive/primitive_creation/p1/primitives.rs.

namespace TedToolkit.Geometry;

/// <summary>Specifies which bounded regions of two planar sheets to retain.</summary>
public enum PlanarBooleanOperation
{
    /// <summary>Retains regions of either sheet.</summary>
    Union,
    /// <summary>Retains regions shared by both sheets.</summary>
    Intersection,
    /// <summary>Retains regions of the first sheet outside the second.</summary>
    Difference,
    /// <summary>Retains regions covered by exactly one sheet.</summary>
    ExclusiveOr,
    /// <summary>Retains regions of either sheet and keeps the cuts between the selected regions.</summary>
    Merge,
}

public sealed partial class Brep
{
    /// <summary>Combines the bounded regions of two coplanar polygonal sheets.</summary>
    /// <param name="first">The first polygonal sheet or an empty body.</param>
    /// <param name="second">The second polygonal sheet or an empty body.</param>
    /// <param name="operation">The rule for retaining regions. Swap the sheets to subtract the first from the second.</param>
    /// <param name="tolerance">The positive model-space tolerance for identifying a common plane. Defaults to the larger body tolerance.</param>
    /// <param name="cancellationToken">Cancels contour construction and assembly.</param>
    /// <returns>A sheet in the first available plane with a loop per hole. Merge retains the separate area fragments.</returns>
    /// <remarks>Line and point contacts do not contribute area. The output is an empty body when no area remains.</remarks>
    /// <exception cref="ArgumentNullException">An operand is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The operation or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The operands are outside the supported planar polygonal sheet scope.</exception>
    /// <exception cref="ArithmeticException">The contour construction cannot resolve a valid region.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep BooleanPlanar(Brep first, Brep second, PlanarBooleanOperation operation, double? tolerance = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        if (operation is not (PlanarBooleanOperation.Union or PlanarBooleanOperation.Intersection or
            PlanarBooleanOperation.Difference or PlanarBooleanOperation.ExclusiveOr or PlanarBooleanOperation.Merge))
            throw new ArgumentOutOfRangeException(nameof(operation));
        if (tolerance is { } value && (!(value > 0) || !double.IsFinite(value)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var zone = tolerance ?? Math.Max(first.Tolerance, second.Tolerance);
        return BrepStitcher.CombinePlanarSheets(first, second, operation, zone > 0 ? zone : DefaultTolerance, cancellationToken);
    }
}
