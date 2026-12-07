// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/surface_cvs.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    private const int MaxSoftSelectionControls = 1 << 20;
    private const double MaxEditCoordinate = 1e9;

    /// <summary>Finds the control indices tied together at seams and poles of a portable spline.</summary>
    /// <param name="surface">The portable spline whose control net is read.</param>
    /// <param name="tolerance">The finite nonnegative distance between matching controls.</param>
    /// <returns>The tied groups and their members in control grid order.</returns>
    public static ImmutableArray<ImmutableArray<SurfaceControlPointIndex>> GetTiedControlPoints(SplineSurfaceRecord surface,
        double tolerance = 1e-5) => ReadEditSurface(surface).GetTiedControlPoints(tolerance);

    /// <summary>Sets absolute positions in a portable spline's control net, including tied points.</summary>
    /// <param name="surface">The spline to edit.</param>
    /// <param name="moves">Replacements in application order, with the last move of a tied group taking precedence.</param>
    /// <param name="tieTolerance">The finite nonnegative distance between matching controls.</param>
    /// <returns>A spline with the edited controls and the original knots, degrees and weights.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An index or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">A replacement exceeds the coordinate limit of 1e9 in either direction.</exception>
    public static SplineSurfaceRecord SetControlPoints(SplineSurfaceRecord surface, ReadOnlySpan<SurfaceControlPointMove> moves,
        double tieTolerance = 1e-5)
    {
        CheckControlPointMoves(moves);
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(ReadEditSurface(surface).WithControlPointMoves(moves, tieTolerance));
    }

    /// <summary>Displaces selected controls in a portable spline with optional falloff and seam and pole ties.</summary>
    /// <param name="surface">The spline to edit, with at most 1,048,576 controls.</param>
    /// <param name="selected">The selected control indices.</param>
    /// <param name="displacement">The displacement of a fully selected control.</param>
    /// <param name="falloff">The influence of the selection on nearby indices.</param>
    /// <param name="tieTolerance">The finite nonnegative distance between matching controls.</param>
    /// <returns>A spline with the edited controls and the original knots, degrees and weights.</returns>
    public static SplineSurfaceRecord MoveControlPoints(SplineSurfaceRecord surface, ReadOnlySpan<SurfaceControlPointIndex> selected,
        Vector3d displacement, SurfaceControlFalloff falloff = default, double tieTolerance = 1e-5) =>
        WriteDisplacedSurface(ReadSoftSelectionSurface(surface, displacement).MoveControlPoints(selected, displacement, falloff, tieTolerance));

    /// <summary>Displaces selected control lines in a portable spline with optional falloff and seam and pole ties.</summary>
    /// <param name="surface">The spline to edit, with at most 1,048,576 controls.</param>
    /// <param name="fixedAxis">U selects rows and V selects columns.</param>
    /// <param name="selected">The selected line indices.</param>
    /// <param name="displacement">The displacement of a fully selected line.</param>
    /// <param name="falloff">The influence across neighboring lines.</param>
    /// <param name="tieTolerance">The finite nonnegative distance between matching controls.</param>
    /// <returns>A spline with the edited controls and the original knots, degrees and weights.</returns>
    public static SplineSurfaceRecord MoveControlLines(SplineSurfaceRecord surface, SurfaceParameterAxis fixedAxis,
        ReadOnlySpan<int> selected, Vector3d displacement, SurfaceControlFalloff falloff = default, double tieTolerance = 1e-5) =>
        WriteDisplacedSurface(ReadSoftSelectionSurface(surface, displacement).MoveControlLines(fixedAxis, selected, displacement, falloff, tieTolerance));

    private static BSplineSurface ReadEditSurface(SplineSurfaceRecord surface) => (BSplineSurface)SurfaceConverter.ToKernel(surface);

    private static BSplineSurface ReadSoftSelectionSurface(SplineSurfaceRecord surface, Vector3d displacement)
    {
        ArgumentNullException.ThrowIfNull(surface);
        CheckControlSelection(surface.Controls.Length, displacement);
        return ReadEditSurface(surface);
    }

    private static SplineSurfaceRecord WriteDisplacedSurface(BSplineSurface spline)
    {
        CheckDisplacedSurface(spline);
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(spline);
    }

    internal static void CheckControlPointMoves(ReadOnlySpan<SurfaceControlPointMove> moves)
    {
        foreach (var move in moves)
            CheckEditCoordinates(move.Position.X, move.Position.Y, move.Position.Z, nameof(moves));
    }

    internal static void CheckControlSelection(int count, Vector3d displacement)
    {
        if (count > MaxSoftSelectionControls)
            throw new ArgumentException("The control net is too large for a soft selection.");
        CheckDisplacementCoordinates(displacement);
    }

    internal static void CheckDisplacementCoordinates(Vector3d displacement) =>
        CheckEditCoordinates(displacement.X, displacement.Y, displacement.Z, nameof(displacement));

    internal static void CheckDisplacedSurface(BSplineSurface spline)
    {
        foreach (var point in spline.ControlPoints)
            CheckEditCoordinates(point.X, point.Y, point.Z, "displacement");
    }

    internal static void CheckEditCoordinates(double x, double y, double z, string parameterName)
    {
        if (!(Math.Abs(x) <= MaxEditCoordinate && Math.Abs(y) <= MaxEditCoordinate && Math.Abs(z) <= MaxEditCoordinate))
            throw new ArgumentException("Each coordinate must have an absolute value at most 1e9.", parameterName);
    }
}
