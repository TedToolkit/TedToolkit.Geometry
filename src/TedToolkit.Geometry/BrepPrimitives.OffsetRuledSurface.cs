// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts primitive/primitive_creation/p3/ruled.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds a ruled spline wall from a fitted offset piece and its generating splines.</summary>
    /// <param name="offset">The spline of the offset piece before placement.</param>
    /// <param name="provenance">Indices of the source segment and, for a corner, the following segment.</param>
    /// <param name="generators">The generating splines in composite segment order, oriented along traversal.</param>
    /// <param name="signedOffset">The signed offset distance used to locate a conical apex.</param>
    /// <param name="placement">The rigid placement of the offset rail.</param>
    /// <param name="tolerance">The positive model-space tolerance for degree reduction and short rails.</param>
    /// <param name="samePointTolerance">The positive squared-distance threshold for corner joints.
    /// The same number is used as the parameter tolerance for matching spline knots.</param>
    /// <returns>The placed offset or cone apex at U=0, and the generator or corner pivot at U=1.</returns>
    /// <remarks>Lengths use the active domains of the two rails. End caps require their own construction.</remarks>
    /// <exception cref="ArgumentException">The provenance or placement is invalid, or both rails are too short.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance or the offset distance is invalid.</exception>
    public static BSplineSurface CreateOffsetRuledSurface(BSplineCurve offset, CurveOffsetProvenance provenance,
        ReadOnlySpan<BSplineCurve> generators, double signedOffset, Frame3d placement = default,
        double tolerance = Brep.DefaultTolerance, double samePointTolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(offset);
        if (!double.IsFinite(signedOffset))
            throw new ArgumentOutOfRangeException(nameof(signedOffset));
        if (!(tolerance > 0 && double.IsFinite(2 * tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(samePointTolerance > 0 && double.IsFinite(samePointTolerance)))
            throw new ArgumentOutOfRangeException(nameof(samePointTolerance));
        ValidateFrame(placement);

        var source = ReadOffsetGenerator(generators, provenance.Source.SegmentIndex);
        var first = offset.ReduceDegree(tolerance, asFarAsPossible: true).Curve;
        var second = source;
        var corner = provenance.Kind is not CurveOffsetPieceKind.Segment;
        if (corner)
        {
            if (provenance.Kind is not (CurveOffsetPieceKind.IncomingExtension or CurveOffsetPieceKind.Fillet or
                CurveOffsetPieceKind.Chamfer or CurveOffsetPieceKind.OutgoingExtension or CurveOffsetPieceKind.Fallback) ||
                provenance.Following is not { } following)
                throw new ArgumentException("A corner requires both generating segments.", nameof(provenance));
            var next = ReadOffsetGenerator(generators, following.SegmentIndex);
            second = CreateOffsetPointRail(FindOffsetCornerPivot(source, next, first, samePointTolerance));
        }

        if (!corner && TryGetOffsetApex(source, first, signedOffset, placement, tolerance, out var apex))
            first = CreateOffsetPointRail(apex);
        else
            first = MapProfile(first, placement.ToWorld);

        if (first.GetArcLength() < 2 * tolerance && second.GetArcLength() < 2 * tolerance)
            throw new ArgumentException("Both ruled rails are shorter than twice the model tolerance.", nameof(offset));

        var aligned = BSplineCurve.MakeCompatible([first, second], samePointTolerance);
        if (corner && !ReadOffsetGenerator(generators, 0).Weights.IsEmpty && !aligned[0].Weights.IsEmpty)
        {
            if (aligned[0].GetArcLength() <= 1e-12)
                aligned[0] = CopyOffsetRailWeights(aligned[0], aligned[1]);
            else
                aligned[1] = CopyOffsetRailWeights(aligned[1], aligned[0]);
        }
        return BSplineSurface.CreateRuledBand(aligned[0], aligned[1]);
    }

    private static BSplineCurve ReadOffsetGenerator(ReadOnlySpan<BSplineCurve> generators, int index) =>
        (uint)index < (uint)generators.Length && generators[index] is { } generator
            ? generator
            : throw new ArgumentException("An offset source index must identify a generating spline.", nameof(generators));

    private static BSplineCurve CreateOffsetPointRail(Point3d point) => new(1, [point, point], [0, 0, 1, 1]);

    private static BSplineCurve CopyOffsetRailWeights(BSplineCurve rail, BSplineCurve reference) =>
        new(rail.Degree, rail.ControlPoints, rail.Knots, reference.Weights);

    private static Point3d FindOffsetCornerPivot(BSplineCurve source, BSplineCurve following, BSplineCurve offset,
        double squaredTolerance)
    {
        var start = source.Evaluate(source.DomainStart);
        var end = source.Evaluate(source.DomainEnd);
        var nextStart = following.Evaluate(following.DomainStart);
        var nextEnd = following.Evaluate(following.DomainEnd);
        var offsetStart = offset.Evaluate(offset.DomainStart);
        var offsetEnd = offset.Evaluate(offset.DomainEnd);
        var startsAtJoint = start.OffsetFrom(nextStart).LengthSquared < squaredTolerance ||
            end.OffsetFrom(nextStart).LengthSquared < squaredTolerance;
        var endsAtJoint = start.OffsetFrom(nextEnd).LengthSquared < squaredTolerance ||
            end.OffsetFrom(nextEnd).LengthSquared < squaredTolerance;

        // Two links can close a loop at both endpoints. Use the local joint before placing the offset.
        return startsAtJoint && (!endsAtJoint || Score(nextStart) <= Score(nextEnd)) ? nextStart : nextEnd;

        double Score(Point3d point) => point.OffsetFrom(offsetStart).LengthSquared + point.OffsetFrom(offsetEnd).LengthSquared;
    }

    private static bool TryGetOffsetApex(BSplineCurve source, BSplineCurve offset, double signedOffset, Frame3d placement,
        double tolerance, out Point3d apex)
    {
        apex = default;
        var start = source.Evaluate(source.DomainStart);
        var end = source.Evaluate(source.DomainEnd);
        var offsetStart = offset.Evaluate(offset.DomainStart);
        if (start.OffsetFrom(offsetStart).LengthSquared <= end.OffsetFrom(offsetStart).LengthSquared ||
            !source.TryReadOffsetCircle(tolerance / 8, out var circle, out var sweep) || sweep == Math.Tau)
            return false;

        if (signedOffset == 0)
            throw new ArgumentOutOfRangeException(nameof(signedOffset), "A conical apex requires a nonzero offset distance.");
        var center = placement.ToWorld(circle.Center.OffsetFrom(default));
        var translation = placement.Origin.OffsetFrom(default).Scale(circle.Radius / signedOffset);
        apex = center.Add(translation).AsPoint();
        if (!apex.IsFinite)
            throw new ArithmeticException("The offset cone apex cannot be represented.");
        return true;
    }
}
