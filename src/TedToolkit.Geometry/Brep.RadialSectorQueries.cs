// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p2.rs::is_tangent_sector and is_convex_radial_sector.
// The directed angle follows topology/edgeuse/p3.rs::calc_sector_angle and geom/vector3d.rs::is_inside_sector.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Measures the angle from an edge use to its radial partner through the selected face side.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural loop order.</param>
    /// <param name="faceUse">The face and side that select the sector.</param>
    /// <param name="edgeParameter">The finite parameter in the edge's original units. Values outside the edge interval are clamped.</param>
    /// <param name="angleRadians">The directed sector angle in [0, 2π] on success.</param>
    /// <returns>True when both inward directions can be evaluated.</returns>
    /// <remarks>The partner lies across the angle's sweep towards the first face's oriented normal. Opposed inward
    /// directions give π. Coincident inward directions give zero, including both sides of a free sheet edge.</remarks>
    /// <exception cref="ArgumentException">The occurrence belongs to another face or has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID or occurrence index is invalid, or the parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    public bool TryGetRadialSectorAngle(BrepEdgeUseReference edgeUse, BrepFaceUse faceUse, double edgeParameter,
        out double angleRadians)
    {
        if (!double.IsFinite(edgeParameter))
            throw new ArgumentOutOfRangeException(nameof(edgeParameter));
        angleRadians = 0;
        var (partner, partnerSide, _, _) = ReadRadialSector(edgeUse, faceUse);
        if (partner is not { } neighbor ||
            !TryGetEdgeUseBinormal(edgeUse, edgeParameter, faceUse, out var first) ||
            !TryGetEdgeUseBinormal(neighbor, edgeParameter, partnerSide, out var second))
            return false;

        var a = first.Binormal;
        var b = second.Binormal;
        angleRadians = a.AngleTo(b);
        var average = a.Add(b).Scale(.5);
        if (average.Length < BinormalEffectiveZero || !average.TryNormalizeDirection(out var middle))
            return true;

        if (!IsDirectionInsideSector(middle, a, first.FaceNormal, b))
            angleRadians = Math.Tau - angleRadians;
        return true;
    }

    private static bool IsDirectionInsideSector(Vector3d direction, Vector3d start, Vector3d normal, Vector3d end)
    {
        var axis = start.Cross(normal);
        if (!axis.TryNormalizeDirection(out var unitAxis))
            unitAxis = new(0, 0, 1);
        var sweep = ProjectedAngle(unitAxis, start, end);
        var midAngle = ProjectedAngle(unitAxis, start, direction);
        if (sweep < 0)
            sweep += Math.Tau;
        if (midAngle < -BinormalEffectiveZero)
            midAngle += Math.Tau;
        var touchesWrap = Math.Abs(midAngle - sweep) >= Math.Tau - BinormalEffectiveZero;
        return touchesWrap || midAngle > -BinormalEffectiveZero && midAngle < sweep + BinormalEffectiveZero;
    }

    /// <summary>Tests the inward directions of an edge use and its radial partner at five interior stations.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural loop order.</param>
    /// <param name="faceUse">The face and the side selecting the radial sector.</param>
    /// <param name="angleToleranceRadians">The allowed deviation from perpendicular to the other face normal, in [0, π/2].</param>
    /// <param name="coincidenceTest">Whether the two inward directions must point the same way. Ordinary tangency requires opposite directions.</param>
    /// <param name="projectWhenTrimMissing">Whether to use direct projection for missing UV trims.</param>
    /// <param name="cancellationToken">Cancels the samples.</param>
    /// <returns>The sampled decision, false for a lamina edge, or null when a sector cannot be evaluated.</returns>
    /// <exception cref="ArgumentException">The occurrence belongs to another face or has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, occurrence index, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool? IsRadialSectorTangent(BrepEdgeUseReference edgeUse, BrepFaceUse faceUse, double angleToleranceRadians,
        bool coincidenceTest = false, bool projectWhenTrimMissing = false, CancellationToken cancellationToken = default)
    {
        ValidateSectorAngle(angleToleranceRadians);
        var (partner, partnerSide, edge, isLamina) = ReadRadialSector(edgeUse, faceUse);
        cancellationToken.ThrowIfCancellationRequested();
        if (isLamina)
            return false;
        if (partner is not { } neighbor)
            return null;
        return MeasureRadialSectorTangency(edgeUse, faceUse, neighbor, partnerSide, edge, angleToleranceRadians,
            coincidenceTest, projectWhenTrimMissing, cancellationToken);
    }

    private bool? MeasureRadialSectorTangency(BrepEdgeUseReference edgeUse, BrepFaceUse faceUse,
        BrepEdgeUseReference neighbor, BrepFaceUse partnerSide, BrepEdge edge, double angleToleranceRadians,
        bool coincidenceTest, bool projectWhenTrimMissing, CancellationToken cancellationToken)
    {
        var limit = Math.Cos(Math.PI / 2 - angleToleranceRadians);
        ReadOnlySpan<double> fractions = [.34, .78, .55, .12, .93];
        foreach (var fraction in fractions)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var parameter = edge.Interval.Evaluate(fraction);
            if (!TryGetEdgeUseBinormal(edgeUse, parameter, faceUse, out var first, projectWhenTrimMissing: projectWhenTrimMissing) ||
                !TryGetEdgeUseBinormal(neighbor, parameter, partnerSide, out var second, projectWhenTrimMissing: projectWhenTrimMissing))
                return null;
            var sense = first.Binormal.Dot(second.Binormal);
            if ((coincidenceTest ? sense < 0 : sense > 0) ||
                Math.Abs(first.Binormal.Dot(second.FaceNormal)) > limit || Math.Abs(second.Binormal.Dot(first.FaceNormal)) > limit)
                return false;
        }
        return true;
    }

    /// <summary>Tests a radial sector for concavity at evenly spaced interior stations.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural loop order.</param>
    /// <param name="faceUse">The face and the side selecting the radial sector.</param>
    /// <param name="sampleCount">The nonnegative number of interior stations.</param>
    /// <param name="angleToleranceRadians">The allowed concavity, in [0, π/2].</param>
    /// <param name="stepOff">Whether to sample twenty edge tolerances inward on both faces.</param>
    /// <param name="cancellationToken">Cancels evaluation of the stations.</param>
    /// <returns>True when no station shows concavity, false when one does, or null when an evaluation fails.</returns>
    /// <exception cref="ArgumentException">The occurrence belongs to another face or has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, occurrence index, sample count, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool? IsRadialSectorConvex(BrepEdgeUseReference edgeUse, BrepFaceUse faceUse, int sampleCount,
        double angleToleranceRadians = 0, bool stepOff = false, CancellationToken cancellationToken = default)
    {
        ValidateSectorAngle(angleToleranceRadians);
        ArgumentOutOfRangeException.ThrowIfNegative(sampleCount);
        var (partner, partnerSide, edge, _) = ReadRadialSector(edgeUse, faceUse);
        cancellationToken.ThrowIfCancellationRequested();
        if (partner is not { } neighbor)
            return null;

        var step = stepOff ? 20 * edge.Tolerance : 0;
        if (!double.IsFinite(step))
            return null;
        var limit = angleToleranceRadians == 0 ? -BinormalEffectiveZero : Math.Cos(Math.PI / 2 - angleToleranceRadians);
        for (var i = 0; i < sampleCount; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var parameter = edge.Interval.Evaluate((i + 1d) / (sampleCount + 1d));
            if (!TryGetEdgeUseBinormalStepOff(edgeUse, parameter, faceUse, step, out var first, cancellationToken: cancellationToken) ||
                !TryGetEdgeUseBinormalStepOff(neighbor, parameter, partnerSide, step, out var second, cancellationToken: cancellationToken))
                return null;
            var a = first.Binormal;
            var b = second.Binormal;
            if (angleToleranceRadians != 0)
            {
                if (!a.TryNormalizeDirection(out var unitA) || !b.TryNormalizeDirection(out var unitB))
                    return null;
                (a, b) = (unitA, unitB);
            }
            if (a.Dot(second.FaceNormal) > limit && b.Dot(first.FaceNormal) > limit)
                return false;
        }
        return true;
    }

    private (BrepEdgeUseReference? Opposite, BrepFaceUse Side, BrepEdge Edge, bool IsLamina) ReadRadialSector(
        BrepEdgeUseReference occurrence, BrepFaceUse faceUse)
    {
        var (_, trim, edge) = RequireFaceEdgeUse(occurrence, faceUse, 0);
        var uses = GetRadialEdgeUses(trim.Edge!.Value);
        var reversed = trim.IsReversed != faceUse.IsReversed;
        for (var i = 0; i < uses.Length; i++)
        {
            var candidate = uses[i];
            if (candidate.Face != occurrence.Face || candidate.LoopIndex != occurrence.LoopIndex || candidate.TrimIndex != occurrence.TrimIndex)
                continue;

            // The adjacent use lies clockwise for an increasing tangent and counterclockwise for a decreasing one.
            var partner = uses[(i + (reversed ? 1 : uses.Length - 1)) % uses.Length];
            return (partner, new(partner.Face, partner.IsUpper == reversed), edge, uses.Length == 1);
        }
        return (null, default, edge, false);
    }

    private static void ValidateSectorAngle(double angleToleranceRadians)
    {
        if (!(angleToleranceRadians >= 0 && angleToleranceRadians <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceRadians));
    }

    private static double ProjectedAngle(Vector3d axis, Vector3d from, Vector3d to)
    {
        var first = axis.Cross(from).Cross(axis);
        var second = axis.Cross(to).Cross(axis);
        if (first.Length < 10 * BinormalEffectiveZero || second.Length < 10 * BinormalEffectiveZero)
            return 0;
        var angle = first.AngleTo(second);
        return first.Cross(second).Dot(axis) < 0 ? -angle : angle;
    }
}
