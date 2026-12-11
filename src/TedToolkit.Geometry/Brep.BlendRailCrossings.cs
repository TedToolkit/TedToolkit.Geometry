// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts calc_rail_x_edge_with_ops in blend/fillet_solver/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>A side-edge crossing and the paired contacts of the original blend.</summary>
/// <param name="Side">The edge occurrence on the crossing rail's support.</param>
/// <param name="EdgeParameter">The solved parameter in the original spatial edge interval.</param>
/// <param name="Contacts">The crossing contact followed by its mate on the other support.</param>
public readonly record struct BrepBlendRailCrossing(BrepEdgeUseReference Side, double EdgeParameter,
    BrepBlendSectionContacts Contacts);

/// <summary>Resolved crossings indexed by the two original rails.</summary>
/// <param name="First">The first rail's crossing, if requested by the step.</param>
/// <param name="Second">The second rail's crossing, if requested by the step.</param>
public readonly record struct BlendRolloverStepCrossings(BrepBlendRailCrossing? First, BrepBlendRailCrossing? Second);

public sealed partial class Brep
{
    /// <summary>Solves the two constant-offset contacts where a rail crosses a side edge.</summary>
    /// <param name="side">The edge occurrence on the crossing rail's original support face.</param>
    /// <param name="otherFace">The original support of the other rail.</param>
    /// <param name="crossingOffset">The signed distance along the crossing support's natural normal.</param>
    /// <param name="otherOffset">The signed distance along the other support's natural normal.</param>
    /// <param name="crossing">The crossing and paired contacts on success.</param>
    /// <param name="edgeSeed">The starting spatial edge parameter, or null to try interior samples.</param>
    /// <param name="otherSeed">The initial UV point on the other support, or null to project each starting sample.</param>
    /// <param name="tolerance">The positive finite model-space tolerance, added to the side edge's tolerance.</param>
    /// <param name="cancellationToken">Cancels intersection solving.</param>
    /// <returns>True when both contacts share an offset center and the first lies on the modeled edge.</returns>
    /// <remarks>The crossing retains the edge occurrence's original UV chart. The other contact can fall outside its
    /// face trims. Edge and trim domains are paired by their intrinsic direction and normalized parameter.</remarks>
    /// <exception cref="ArgumentException">The occurrence has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face, occurrence index, offset, seed, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySolveBlendRailCrossing(BrepEdgeUseReference side, BrepFaceId otherFace, double crossingOffset,
        double otherOffset, out BrepBlendRailCrossing crossing, double? edgeSeed = null, Point2d? otherSeed = null,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        return TrySolveBlendRailCrossingCore(side, this, otherFace, crossingOffset, otherOffset, out crossing,
            edgeSeed, otherSeed, tolerance, cancellationToken);
    }

    private bool TrySolveBlendRailCrossingCore(BrepEdgeUseReference side, Brep otherBody, BrepFaceId otherFace,
        double crossingOffset, double otherOffset, out BrepBlendRailCrossing crossing, double? edgeSeed,
        Point2d? otherSeed, double tolerance, CancellationToken cancellationToken)
    {
        ValidateRailCrossingOffsets(crossingOffset, otherOffset, tolerance);
        var (face, trim, edge) = RequireFaceEdgeUse(side);
        var opposite = otherBody.RequireFaceForQuery(otherFace);
        if (edgeSeed is { } parameter && (!double.IsFinite(parameter) || !edge.Interval.Contains(parameter)))
            throw new ArgumentOutOfRangeException(nameof(edgeSeed));
        if (otherSeed is { } uv && (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y)))
            throw new ArgumentOutOfRangeException(nameof(otherSeed));
        cancellationToken.ThrowIfCancellationRequested();
        crossing = default;
        var accuracy = tolerance + edge.Tolerance;
        if ((ReferenceEquals(this, otherBody) && side.Face == otherFace) || edge.Interval.Length <= 0 || !double.IsFinite(accuracy) ||
            face.ProceduralBlend is not null || opposite.ProceduralBlend is not null)
            return false;

        try
        {
            Func<double, (Point2d Point, Vector2d Tangent)> evaluateTrim;
            if (trim.ParameterCurve is { } authored)
            {
                var length = authored.DomainEnd - authored.DomainStart;
                evaluateTrim = fraction => ReadSample(ReadEdgeUseUv(authored, fraction, false, true), length);
            }
            else
            {
                var fitTolerance = Math.Clamp(accuracy, 1e-12, SurfaceParameterCurves.MaximumTolerance);
                if (!SurfaceParameterCurves.TryRecoverFittedEdge(face.Surface, new(edge.Curve, edge.Interval),
                        out var fitted, fitTolerance, face.Surface.ActiveSurfaceBounds))
                    return false;
                var length = fitted.DomainEnd - fitted.DomainStart;
                evaluateTrim = fraction => ReadSample(ReadEdgeUseUv(fitted, fraction, false, true), length);
            }
            var first = ReadRailCrossingSupport(face, crossingOffset);
            var second = ReadRailCrossingSupport(opposite, otherOffset);
            var projector = otherSeed.HasValue ? null : new SurfaceProjector(second.Support.Surface);
            var start = edgeSeed.HasValue ? 0 : 1;
            var stop = edgeSeed.HasValue ? 0 : 9;
            for (var i = start; i <= stop; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var fraction = edgeSeed is { } seed ? (seed - edge.Interval.Min) / edge.Interval.Length : i * .1;
                var edgePoint = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction), EdgeUseEvaluationSide(fraction));
                var (seedA, _) = evaluateTrim(fraction);
                var seedB = otherSeed.GetValueOrDefault();
                if (projector is not null)
                {
                    if (!projector.TryProject(edgePoint, out var projection))
                        continue;
                    seedB = projection.Parameters;
                }
                if (!ExactRoundBuilder.TrySolveRailCrossing(first with { Seed = seedA },
                        second with { Seed = seedB }, evaluateTrim, fraction, opposite.Surface.ActiveSurfaceBounds, accuracy, cancellationToken,
                        out var center, out var a, out var b, out var solved))
                    continue;
                var edgeParameter = edge.Interval.Evaluate(solved);
                if (a.Point.OffsetFrom(edge.Curve.Evaluate(edgeParameter, EdgeUseEvaluationSide(solved))).Length > accuracy)
                    continue;
                crossing = new(side, edgeParameter, new(center, new(side.Face, a.Parameters, a.Point),
                    new(otherFace, b.Parameters, b.Point)));
                return true;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }

        return false;

        static (Point2d, Vector2d) ReadSample(BrepEdgeUseUvSample sample, double parameterLength)
        {
            var tangent = sample.Tangent!.Value;
            return (sample.Point, new(tangent.X * parameterLength, tangent.Y * parameterLength));
        }
    }

    /// <summary>Resolves the side crossings selected by a staged rollover step.</summary>
    /// <param name="step">The side decisions and longitudinal hint returned by rollover scheduling.</param>
    /// <param name="first">The first original rail.</param>
    /// <param name="second">The second original rail.</param>
    /// <param name="firstOffset">The signed distance on the first support.</param>
    /// <param name="secondOffset">The signed distance on the second support.</param>
    /// <param name="crossings">The resolved crossings on success.</param>
    /// <param name="tolerance">The positive finite model-space tolerance, added to each side edge's tolerance.</param>
    /// <param name="cancellationToken">Cancels intersection solving.</param>
    /// <returns>True when every selected crossing is solved, including steps without a crossing.</returns>
    /// <remarks>A nontangent corner requires a separate intersection against the next support and returns false.
    /// Results retain crossing-first contact order on each side.</remarks>
    /// <exception cref="ArgumentNullException">An original rail is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face, offset, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySolveBlendRolloverStepCrossings(BlendRolloverStep step, BlendRolloverRail first, BlendRolloverRail second,
        double firstOffset, double secondOffset, out BlendRolloverStepCrossings crossings, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(first.Curve);
        ArgumentNullException.ThrowIfNull(second.Curve);
        ValidateRailCrossingOffsets(firstOffset, secondOffset, tolerance);
        _ = RequireFaceForQuery(first.Face);
        _ = RequireFaceForQuery(second.Face);
        cancellationToken.ThrowIfCancellationRequested();
        crossings = default;
        if (!TryRead(step.First, first, second, firstOffset, secondOffset, out var a) ||
            !TryRead(step.Second, second, first, secondOffset, firstOffset, out var b))
            return false;
        crossings = new(a, b);
        return true;

        bool TryRead(BlendRolloverSideChoice choice, BlendRolloverRail rail, BlendRolloverRail other,
            double offset, double pairedOffset, out BrepBlendRailCrossing? result)
        {
            result = null;
            if (choice.Edge is not { } edge)
                return true;
            if (step.Next.Corner.HasValue && !choice.IsTangent || ReadRolloverOccurrence(rail.Face, edge) is not { } occurrence)
                return false;

            double? seed = null;
            if (step.SplitHint is { } hint)
            {
                var parameter = (rail.Interval ?? new(rail.Curve.DomainStart, rail.Curve.DomainEnd)).Clamp(hint);
                var point = rail.Curve.Evaluate(parameter);
                seed = ClosestPointOnEdge(edge, point)?.EdgeParameter;
                if (seed is null)
                    return false;
            }
            if (!TrySolveBlendRailCrossing(occurrence, other.Face, offset, pairedOffset, out var crossing, seed,
                    tolerance: tolerance, cancellationToken: cancellationToken))
                return false;
            result = crossing;
            return true;
        }
    }

    private static RoundStationSupport ReadRailCrossingSupport(BrepFace face, double offset) =>
        ReadJoinPlane(face) is { } plane ? new(new(plane, offset), default) : ReadSpineSupport(face, offset, default);

    private static void ValidateRailCrossingOffsets(double crossingOffset, double otherOffset, double tolerance)
    {
        if (!double.IsFinite(crossingOffset))
            throw new ArgumentOutOfRangeException(nameof(crossingOffset));
        if (!double.IsFinite(otherOffset))
            throw new ArgumentOutOfRangeException(nameof(otherOffset));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }
}
