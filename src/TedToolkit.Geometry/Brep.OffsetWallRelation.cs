// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/offset_wall.rs::offset_relation, defined_thickness and one_surface_sense.

namespace TedToolkit.Geometry;

/// <summary>The geometric evidence supporting a measured offset wall.</summary>
public enum BrepOffsetWallProof
{
    /// <summary>The thickness follows from the analytic supports and their alignment.</summary>
    Analytic,
    /// <summary>The thickness follows from verified offset definitions on proved identical spline supports.</summary>
    Definition,
    /// <summary>The supplied reading has a certified normal-offset enclosure across the two form charts.</summary>
    Certified,
}

/// <summary>Describes an established relation between two faces of a measured wall.</summary>
/// <param name="Thickness">The supported wall thickness, in model units.</param>
/// <param name="Bound">The upper bound on the deviation from that thickness, in model units.</param>
/// <param name="Proof">How the wall geometry was established.</param>
public readonly record struct BrepOffsetWallRelation(double Thickness, double Bound, BrepOffsetWallProof Proof);

public sealed partial class Brep
{
    /// <summary>Determines how two wall supports agree with a measured thickness.</summary>
    /// <param name="face">The first face in this snapshot.</param>
    /// <param name="other">The second snapshot. This can be the same body.</param>
    /// <param name="otherFace">The second face in its snapshot.</param>
    /// <param name="reading">The finite positive wall thickness measured in model units.</param>
    /// <param name="budget">The finite positive maximum deviation in model units.</param>
    /// <param name="cancellationToken">Cancels spline identity, form verification and offset fitting.</param>
    /// <returns>The supported thickness and deviation bound, or null where the proof cannot be completed.</returns>
    /// <remarks>The caller identifies the material wall. Analytic supports take precedence. A retained
    /// offset must certify its stored form before use. An exact whole-chart identity determines the relative
    /// normal sense of two offset bases. Without a usable definition thickness, the measured reading
    /// must pass an independent inward offset proof over the complete charts, charging both form bounds.
    /// The fit uses the first face when both carry definitions. Each retained form used for fitting
    /// must also be proved within its body's tolerance.</remarks>
    /// <exception cref="ArgumentNullException">The second body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, thickness reading or budget is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepOffsetWallRelation? GetOffsetWallRelation(BrepFaceId face, Brep other, BrepFaceId otherFace, double reading,
        double budget, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(reading > 0 && double.IsFinite(reading)))
            throw new ArgumentOutOfRangeException(nameof(reading));
        if (!(budget > 0 && double.IsFinite(budget)))
            throw new ArgumentOutOfRangeException(nameof(budget));
        cancellationToken.ThrowIfCancellationRequested();
        var a = RequireFaceForQuery(face);
        var b = other.RequireFaceForQuery(otherFace);
        if (MeasureAnalyticWall(a, b).HasValue)
        {
            var exact = GetAnalyticOffsetRelation(face, other, otherFace, reading, budget);
            return exact is { } pair ? new(pair.Thickness, pair.Bound, BrepOffsetWallProof.Analytic) : null;
        }

        var left = a.OffsetDefinition;
        var right = b.OffsetDefinition;
        if (left is not null || right is not null)
        {
            if (!ReadSheetProofSide(this, face, a, cancellationToken, out _, out var leftError) ||
                !ReadSheetProofSide(other, otherFace, b, cancellationToken, out _, out var rightError))
                return null;
            var error = leftError + rightError;
            if (error > budget)
                return null;
            var nominal = ReadDefinedWallThickness(a, b, reading, budget, error, cancellationToken);
            if (nominal is { } value)
                return new(value, error, BrepOffsetWallProof.Definition);
            // The fallback offsets a form, not the exact geometry of its definition.
            // Certify the full chart at the body's zone tolerance. This covers all nine
            // form stations required by offset_wall.rs::patch.
            if (!InsideZone(a, left, Tolerance) || !InsideZone(b, right, other.Tolerance))
                return null;
        }

        // Fit the side without a definition if exactly one is retained. Otherwise
        // use the first side and its material sense. The bound charges both forms.
        var gap = left is not null && right is null
            ? other.GetOffsetSheetBound(otherFace, this, face, reading, budget, cancellationToken)
            : GetOffsetSheetBound(face, other, otherFace, reading, budget, cancellationToken);
        return gap is { } bound ? new(reading, bound, BrepOffsetWallProof.Certified) : null;

        bool InsideZone(BrepFace side, OffsetFaceDefinition? definition, double tolerance) =>
            definition is null || definition.FormDeviationBound <= tolerance ||
            definition.Basis.CertifyMappedNormalOffset(side.NurbsForm, definition.Distance, tolerance,
                definition.ParameterMap, cancellationToken);
    }

    private static double? ReadDefinedWallThickness(BrepFace a, BrepFace b, double reading, double budget,
        double bounds, CancellationToken token)
    {
        var left = a.OffsetDefinition;
        var right = b.OffsetDefinition;
        // The whole-basis identity must cover the chart of every retained definition.
        if ((left is not null && !CoversBasis(a, left)) || (right is not null && !CoversBasis(b, right)))
            return null;
        Span<double> values = stackalloc double[3];
        var count = 0;
        if (right is not null && Sense(right.Basis, a.NurbsForm).HasValue)
            values[count++] = Math.Abs(right.Distance);
        if (left is not null && Sense(left.Basis, b.NurbsForm).HasValue)
            values[count++] = Math.Abs(left.Distance);
        if (left is not null && right is not null && Sense(left.Basis, right.Basis) is { } orientation)
            values[count++] = Math.Abs(left.Distance - orientation * right.Distance);

        // The first value comes from a definition. The reading can reject that value,
        // but cannot choose whichever of conflicting definitions happens to fit it.
        if (count == 0 || Math.Abs(values[0] - reading) > budget + bounds)
            return null;
        foreach (var value in values[..count])
            if (!(value > 0 && double.IsFinite(value)) || Math.Abs(value - values[0]) > bounds)
                return null;
        return values[0];

        static bool CoversBasis(BrepFace face, OffsetFaceDefinition definition)
        {
            var chart = face.NurbsForm.ActiveSurfaceBounds;
            var map = definition.ParameterMap;
            var image = new Bounds2d(map.ToBasis(chart.Min), map.ToBasis(chart.Max));
            return image == definition.Basis.ActiveSurfaceBounds;
        }

        double? Sense(BSplineSurface first, BSplineSurface second)
        {
            var map = SurfaceIntersections.CertifyBooleanCommonGrid(first, second, token).Map;
            if (map is not { } chart)
                return null;
            return chart.Swap ^ chart.ReverseU ^ chart.ReverseV ? -1d : 1d;
        }
    }
}
