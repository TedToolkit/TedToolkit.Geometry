// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the whole-edge binormal decision in solidcore/src/query/tangent_edge.rs::side_along.

namespace TedToolkit.Geometry;

/// <summary>Reports whether the binormal into a face runs along a direction over an edge occurrence.</summary>
public enum BrepEdgeUseSideAlongStatus
{
    /// <summary>Every inward binormal is within the requested directional component.</summary>
    Within,
    /// <summary>An inward binormal exceeds the directional component.</summary>
    RunsOn,
    /// <summary>The complete decision could not be certified.</summary>
    Undecided,
}

/// <summary>The certified disposition of an edge occurrence and an optional parameter that locates it.</summary>
/// <param name="Status">The whole-edge result.</param>
/// <param name="Parameter">A proved witness for <see cref="BrepEdgeUseSideAlongStatus.RunsOn"/>,
/// or a station in an unresolved piece when available.</param>
public readonly record struct BrepEdgeUseSideAlongResult(BrepEdgeUseSideAlongStatus Status, double? Parameter = null);

public sealed partial class Brep
{
    /// <summary>Compares the inward unit binormal to a direction over an entire edge occurrence.</summary>
    /// <param name="edgeUse">The occurrence in the natural order of the face's trim loops.</param>
    /// <param name="faceUse">The face and side for evaluating the occurrence.</param>
    /// <param name="along">The finite, nonzero direction. Its length does not change the comparison.</param>
    /// <param name="maximumPart">The maximum allowed cosine with <paramref name="along"/>, strictly between −1 and 1.</param>
    /// <param name="cancellationToken">Cancels curve enclosure and subdivision.</param>
    /// <returns>A decision over the complete modeled interval, a proved station beyond the limit, or an unresolved result.</returns>
    /// <remarks>Affine planar supports and edges with finite polynomial or positive-weight rational Bézier forms
    /// admit a whole-edge proof. A singular tangent or exhausted subdivision can leave the result unresolved.</remarks>
    /// <exception cref="ArgumentException">The direction is invalid, or the occurrence has no edge or refers to another face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An ID, occurrence index, or the cosine limit is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepEdgeUseSideAlongResult GetEdgeUseSideAlong(BrepEdgeUseReference edgeUse, BrepFaceUse faceUse,
        Vector3d along, double maximumPart, CancellationToken cancellationToken = default)
    {
        if (!along.TryNormalizeDirection(out _))
            throw new ArgumentException("The direction must be finite and nonzero.", nameof(along));
        if (!(maximumPart > -1 && maximumPart < 1))
            throw new ArgumentOutOfRangeException(nameof(maximumPart));
        cancellationToken.ThrowIfCancellationRequested();
        if (edgeUse.Face != faceUse.Face)
            throw new ArgumentException("The occurrence does not belong to the requested face.", nameof(faceUse));
        var (face, trim, edge) = RequireFaceEdgeUse(edgeUse);
        if (!TryEnclosePlanarSideNormal(face, out var normal))
            return new(BrepEdgeUseSideAlongStatus.Undecided);

        // Reversing the face use changes both the normal and directed tangent. The inward side is unchanged.
        if (trim.IsReversed)
            normal *= -1;
        var direction = new RoundedVector3d(along);
        var directionLength = direction.ScaledLength();
        var range = edge.Interval;
        if (!(directionLength.Low > 0) || !(range.Length > 0 && double.IsFinite(range.Length)))
            return new(BrepEdgeUseSideAlongStatus.Undecided);

        const int maximumHalvings = 24;
        const int maximumPieces = 4096;
        var pending = new Stack<(ParameterInterval Range, int Depth)>();
        pending.Push((range, 0));
        double? undecided = null;
        var pieces = 0;
        while (pending.TryPop(out var piece))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var active = piece.Range;
            var midpoint = active.Min + active.Length * .5;
            if (++pieces > maximumPieces)
                return new(BrepEdgeUseSideAlongStatus.Undecided, undecided ?? midpoint);
            if (!CertifiedCurveSegments.TryRead(edge.Curve, active, reversed: false, subdivisionDepth: 0, out var segments))
                return new(BrepEdgeUseSideAlongStatus.Undecided, midpoint);

            var low = double.PositiveInfinity;
            var high = double.NegativeInfinity;
            foreach (var net in segments)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (++pieces > maximumPieces)
                    return new(BrepEdgeUseSideAlongStatus.Undecided, undecided ?? midpoint);
                var tangent = EncloseSideTangent(net);
                var binormal = normal.Cross(tangent);
                var scale = binormal.ScaledLength() * directionLength;
                if (!(scale.Low > 0) || !double.IsFinite(scale.High))
                {
                    low = double.NegativeInfinity;
                    high = double.PositiveInfinity;
                    break;
                }

                var part = binormal.Dot(direction) / scale;
                low = Math.Min(low, part.Low);
                high = Math.Max(high, part.High);
            }
            if (low > maximumPart)
                return new(BrepEdgeUseSideAlongStatus.RunsOn, midpoint < active.Max ? midpoint : active.Min);
            if (high <= maximumPart)
                continue;
            if (piece.Depth == maximumHalvings || midpoint <= active.Min || midpoint >= active.Max)
            {
                undecided ??= midpoint;
                continue;
            }
            pending.Push((new(midpoint, active.Max), piece.Depth + 1));
            pending.Push((new(active.Min, midpoint), piece.Depth + 1));
        }

        return undecided is null ? new(BrepEdgeUseSideAlongStatus.Within) : new(BrepEdgeUseSideAlongStatus.Undecided, undecided);
    }

    internal static bool TryEnclosePlanarSideNormal(BrepFace face, out RoundedVector3d normal)
    {
        normal = default;
        if (face.ProceduralBlend is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null)
            return false;
        if (face.Plane is { } plane)
        {
            normal = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
            return normal.ScaledLength().Low > 0;
        }
        if (face.Surface is not { DegreeU: 1, DegreeV: 1, Weights.IsEmpty: true } patch ||
            patch.ControlPoints is not [var p00, var p01, var p10, var p11] ||
            !SameDifference(p10.X, p00.X, p11.X, p01.X) || !SameDifference(p10.Y, p00.Y, p11.Y, p01.Y) ||
            !SameDifference(p10.Z, p00.Z, p11.Z, p01.Z))
            return false;

        // An exactly affine tensor patch has a constant, oriented normal. Positive knot span
        // lengths only scale the two corner differences, so they are unnecessary for its direction.
        var origin = new RoundedVector3d(p00);
        normal = (new RoundedVector3d(p10) - origin).Cross(new RoundedVector3d(p01) - origin);
        return normal.ScaledLength().Low > 0;

        static bool SameDifference(double a, double b, double c, double d)
        {
            var first = a - b;
            var second = c - d;
            return double.IsFinite(first) && first == second && DifferenceError(a, b, first) == DifferenceError(c, d, second);
        }

        // Error-free subtraction distinguishes exactly equal differences from equal rounded ones.
        static double DifferenceError(double a, double b, double difference)
        {
            var bPart = a - difference;
            var aPart = difference + bPart;
            return (a - aPart) + (bPart - b);
        }
    }

    private static RoundedVector3d EncloseSideTangent(RoundedSplineControl[] net)
    {
        if (net.Length < 2)
            return default;

        // The positive span width and Bézier degree scale the tangent without affecting its direction.
        var first = net[0];
        if (net.All(control => control.Weight == first.Weight && first.Weight.Low == first.Weight.High))
        {
            var derivative = Position(net[1]) - Position(first);
            for (var i = 1; i + 1 < net.Length; i++)
                derivative = Hull(derivative, Position(net[i + 1]) - Position(net[i]));
            return derivative;
        }

        // In Cartesian space the derivative direction is A'W - AW'. Moving homogeneous controls
        // by one fixed Cartesian origin reduces cancellation and leaves this numerator unchanged.
        var reference = first.Project();
        var value = Position(first) - reference * first.Weight;
        var weight = first.Weight;
        var next = Position(net[1]) - reference * net[1].Weight;
        var slope = next - value;
        var weightSlope = net[1].Weight - weight;
        var prior = value;
        for (var i = 1; i < net.Length; i++)
        {
            var point = Position(net[i]) - reference * net[i].Weight;
            value = Hull(value, point);
            weight = weight.Hull(net[i].Weight);
            slope = Hull(slope, point - prior);
            weightSlope = weightSlope.Hull(net[i].Weight - net[i - 1].Weight);
            prior = point;
        }
        return slope * weight - value * weightSlope;

        static RoundedVector3d Position(RoundedSplineControl control) => new(control.X, control.Y, control.Z);
        static RoundedVector3d Hull(RoundedVector3d a, RoundedVector3d b) => new(a.X.Hull(b.X), a.Y.Hull(b.Y), a.Z.Hull(b.Z));
    }
}
