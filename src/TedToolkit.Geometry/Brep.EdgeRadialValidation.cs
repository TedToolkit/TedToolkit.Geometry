// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/validation/assert_valid/edge.rs::{radial_order,sector_direction}.

namespace TedToolkit.Geometry;

/// <summary>Represents the outcome of checking the geometric order of an edge's radial uses.</summary>
public enum BrepEdgeRadialOrderStatus
{
    /// <summary>The edge has fewer than two face occurrences.</summary>
    NotApplicable,
    /// <summary>The angles in stored cycle order are nondecreasing.</summary>
    Ordered,
    /// <summary>A radial occurrence precedes an earlier one in the geometric sequence.</summary>
    OutOfOrder,
    /// <summary>An occurrence's direction could not be determined.</summary>
    Unmeasured,
}

/// <summary>Represents the radial order outcome and its first available witness.</summary>
/// <param name="Status">The outcome of the check.</param>
/// <param name="UsesStepOff">Whether a nearby tangency triggered measurement away from the edge.</param>
/// <param name="OccurrenceIndex">The index in the radial cycle of the first failed or unmeasured occurrence.</param>
/// <param name="AngleDecrease">The size of the first decrease in radians, when found.</param>
public readonly record struct BrepEdgeRadialOrderCheck(BrepEdgeRadialOrderStatus Status, bool UsesStepOff = false,
    int? OccurrenceIndex = null, double? AngleDecrease = null);

public sealed partial class Brep
{
    /// <summary>Checks that the edge's face occurrences are ordered around its intrinsic tangent.</summary>
    /// <param name="edge">The spatial edge in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the direction and angle scans.</param>
    /// <returns>The outcome and the first invalid angle or unmeasured occurrence.</returns>
    /// <remarks>The check reads the cycle from <see cref="GetRadialEdgeUses"/> at fraction 0.456 of the edge.
    /// If neighboring binormals agree within half a degree, a cylinder seam shared by two panels in the same plane
    /// uses their analytic contact sections where the reading can be certified. Other sectors use the step at twenty edge tolerances. A failed
    /// step keeps that occurrence's boundary direction.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepEdgeRadialOrderCheck CheckEdgeRadialOrder(BrepEdgeId edge, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireEdgeForQuery(edge);
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length < 2)
            return new(BrepEdgeRadialOrderStatus.NotApplicable);
        var native = NativeSweepRadialStarts?[edge.Index];
        var primary = native.HasValue ? uses.IndexOf(native.Value.Occurrence) : 0;
        if (primary < 0)
            return new(BrepEdgeRadialOrderStatus.Unmeasured);
        var parameter = entity.Interval.Evaluate(native is { CarrierIncreasing: false } ? 1 - .456 : .456);
        if (!double.IsFinite(parameter))
            return new(BrepEdgeRadialOrderStatus.Unmeasured);

        var frames = new BrepEdgeUseBinormal[uses.Length];
        var directions = new Vector3d[uses.Length];
        var tangent = default(Vector3d);
        for (var i = 0; i < uses.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var use = uses[i];
            try
            {
                if (!TryGetEdgeUseBinormal(use, parameter, ReadSide(use, i), out frames[i], projectWhenTrimMissing: native.HasValue) ||
                    !frames[i].Binormal.TryNormalizeDirection(out directions[i]) ||
                    (i == primary && !frames[i].Tangent.TryNormalizeDirection(out tangent)))
                    return new(BrepEdgeRadialOrderStatus.Unmeasured, OccurrenceIndex: i);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return new(BrepEdgeRadialOrderStatus.Unmeasured, OccurrenceIndex: i);
            }
        }

        var tieLimit = Math.Cos(Math.PI / 360);
        var stepOff = false;
        for (var i = 0; i < directions.Length; i++)
            stepOff |= directions[i].Dot(directions[(i + 1) % directions.Length]) > tieLimit;
        var distance = 20 * entity.Tolerance;
        if (stepOff && distance > 0 && double.IsFinite(distance) &&
            !TryReadTangentSectionDirections(edge, entity, parameter, tangent, uses, directions, tieLimit, distance, cancellationToken))
        {
            for (var i = 0; i < uses.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var use = uses[i];
                try
                {
                    if (!TryGetEdgeUseBinormalStepOff(use, parameter, ReadSide(use, i), distance, out var point,
                        cancellationToken: cancellationToken))
                        continue;
                    var offset = point.Point.OffsetFrom(frames[i].Point);
                    if (offset.Subtract(tangent.Scale(offset.Dot(tangent))).TryNormalizeDirection(out var direction))
                        directions[i] = direction;
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    // Keep the boundary binormal when the inward section cannot be evaluated.
                }
            }
        }

        if (native is { } source)
            return CheckNativeSweepRadialAngles(directions, primary, source.CoedgeIncreasing, tangent, stepOff);

        const double angleZero = 1e-12 * Math.PI / 180;
        var previous = 0d;
        // The paired radial walk visits the cycle from the primary use in reverse order.
        var radialAxis = tangent.Scale(-1);
        for (var i = directions.Length - 1; i >= 1; i--)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var angle = ProjectedAngle(radialAxis, directions[0], directions[i]);
            if (angle < -angleZero)
                angle += Math.Tau;
            if (angle < previous - angleZero)
                return new(BrepEdgeRadialOrderStatus.OutOfOrder, stepOff, i, previous - angle);
            previous = angle;
        }
        return new(BrepEdgeRadialOrderStatus.Ordered, stepOff);

        BrepFaceUse ReadSide(BrepEdgeUseReference use, int index)
        {
            // Master and radial mate run in opposite directions on their shared carrier.
            var increasing = native is not { } origin || origin.CoedgeIncreasing == (index == primary);
            return new(use.Face, use.IsUpper ^ !increasing);
        }
    }
}
