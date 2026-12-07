// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_corner/topology/mixed_3x2.rs and the edge geometry in blend/fillet_geom/{p4,p5,p6}.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A bounded round chart and its rail on the face shared by both rounds.</summary>
/// <param name="Surface">The round support, with its two rails on opposite parameter boundaries.</param>
/// <param name="CommonRail">The single boundary corresponding to the common face.</param>
/// <param name="Offset">The finite positive round offset in model units.</param>
/// <param name="SectionAxis">The longitudinal direction for a tilted section, or null to use the source edge's tangent.</param>
public sealed record MixedCornerRoundSupport(BSplineSurface Surface, SurfaceBoundarySides CommonRail, double Offset,
    Vector3d? SectionAxis = null);

/// <summary>The directed four-edge rim of a mixed round corner, before the side portions are joined.</summary>
/// <param name="OriginalSide">The original side portion from the old corner to the crossing round.</param>
/// <param name="CrossingSection">The section on the crossing round, ending where both common-face rails meet.</param>
/// <param name="ExtendingSection">The section on the extending round, ending on the continued side.</param>
/// <param name="ContinuedSide">The continued side portion back to the old corner.</param>
public sealed record MixedCornerRim(CoonsCornerSide OriginalSide, CoonsCornerSide CrossingSection,
    CoonsCornerSide ExtendingSection, CoonsCornerSide ContinuedSide);

public static partial class ExactRoundBuilder
{
    /// <summary>Builds the directed rim of a mixed corner from its original body and two bounded round supports.</summary>
    /// <param name="body">The original body before either round is inserted.</param>
    /// <param name="roles">The three incident edge roles in that body.</param>
    /// <param name="crossingRound">The round whose outer rail ends on the original side edge.</param>
    /// <param name="extendingRound">The round whose outer rail ends on the continued side.</param>
    /// <param name="rim">The four oriented spatial curves and their support traces on success.</param>
    /// <param name="modelTolerance">The finite positive model-space tolerance for contacts and lifts.</param>
    /// <param name="cancellationToken">Cancels between intersections and during lift certification.</param>
    /// <returns>True when the four certified edges meet in one directed loop.</returns>
    /// <remarks>The original side trace is on its retained face and the continued trace can use that face's extended support.
    /// The two section traces use their respective round charts, including the original parameter directions.</remarks>
    /// <exception cref="ArgumentNullException">The body, a round, or a round's surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, a round offset, rail side, or axis is invalid.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static bool TryCreateMixedCornerRim(Brep body, MixedCornerSideRoles roles, MixedCornerRoundSupport crossingRound,
        MixedCornerRoundSupport extendingRound, [NotNullWhen(true)] out MixedCornerRim? rim,
        double modelTolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        ValidateRimRound(crossingRound, nameof(crossingRound));
        ValidateRimRound(extendingRound, nameof(extendingRound));
        if (!(modelTolerance > 0 && double.IsFinite(10 * modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        rim = null;
        if (!TryReadMixedCornerFaces(body, roles, out _, out var retainedFace))
            return false;

        try
        {
            var firstCommon = ReadRimRail(crossingRound, common: true);
            var firstSide = ReadRimRail(crossingRound, common: false);
            var secondCommon = ReadRimRail(extendingRound, common: true);
            var secondSide = ReadRimRail(extendingRound, common: false);
            if (!TryFindMixedCornerSideRailCrossing(body, roles, firstSide.Curve, crossingRound.Offset,
                    out var onSide, modelTolerance: modelTolerance, cancellationToken: cancellationToken) ||
                !TryFindMixedCornerCommonRailCrossing(body, roles, firstCommon.Curve, secondCommon.Curve,
                    crossingRound.Offset, extendingRound.Offset, out var shared, modelTolerance: modelTolerance,
                    cancellationToken: cancellationToken) ||
                !TryPrepareMixedCornerSupport(body, roles, extendingRound.Offset, out var support,
                    cancellationToken: cancellationToken) ||
                !TryFindMixedCornerExtendedRailIntersection(body, roles, support, extendingRound.Surface,
                    out var extended, modelTolerance, cancellationToken))
                return false;

            var secondEnd = extended.Contact.FirstParameters;
            var secondStation = secondSide.FixedU ? secondEnd.Y : secondEnd.X;
            if (!secondSide.Domain.Contains(secondStation) ||
                secondSide.Curve.Evaluate(secondStation).OffsetFrom(extended.Contact.Point).Length > modelTolerance)
                return false;

            var corner = body.GetVertex(roles.Vertex).Point;
            if (!TryReadOriginalRimSide(body, roles, retainedFace, onSide.SecondParameter,
                    modelTolerance, cancellationToken, out var original) ||
                !TryReadRimSection(crossingRound.Surface, firstSide.At(onSide.FirstParameter), firstCommon.At(shared.FirstParameter),
                    ReadSectionAxis(roles.CrossingRound, crossingRound), modelTolerance, cancellationToken, out var crossing) ||
                !TryReadRimSection(extendingRound.Surface, secondCommon.At(shared.SecondParameter), secondSide.At(secondStation),
                    ReadSectionAxis(roles.ExtendingRound, extendingRound), modelTolerance, cancellationToken, out var extending) ||
                !TryReadContinuedRimSide(body.GetFace(retainedFace), support.Geometry, extended.Contact.Point, corner,
                    modelTolerance, cancellationToken, out var continued) ||
                !EndsMeet(original, crossing) || !EndsMeet(crossing, extending) ||
                !EndsMeet(extending, continued) || !EndsMeet(continued, original))
                return false;
            rim = new(original, crossing, extending, continued);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }

        bool EndsMeet(CoonsCornerSide before, CoonsCornerSide after) =>
            before.Boundary.Evaluate(before.Boundary.DomainEnd).OffsetFrom(after.Boundary.Evaluate(after.Boundary.DomainStart)).Length
                <= modelTolerance;

        Vector3d ReadSectionAxis(BrepEdgeId id, MixedCornerRoundSupport round)
        {
            if (round.SectionAxis is { } axis)
                return axis;
            var edge = body.GetEdge(id);
            var atStart = edge.StartVertex == roles.Vertex;
            return edge.Curve.EvaluateJet(atStart ? edge.Interval.Min : edge.Interval.Max,
                atStart ? SplineKnotSide.Right : SplineKnotSide.Left).FirstDerivative;
        }
    }

    private static void ValidateRimRound(MixedCornerRoundSupport round, string name)
    {
        ArgumentNullException.ThrowIfNull(round, name);
        ArgumentNullException.ThrowIfNull(round.Surface, name);
        if (!(round.Offset > 0 && double.IsFinite(2 * round.Offset)) ||
            round.CommonRail is not (SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU or
                SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV) ||
            round.SectionAxis is { } axis && !axis.TryNormalizeDirection(out _))
            throw new ArgumentOutOfRangeException(name);
    }

    private readonly record struct MixedRimRail(BSplineCurve Curve, bool FixedU, double Coordinate)
    {
        internal ParameterInterval Domain => new(Curve.DomainStart, Curve.DomainEnd);
        internal Point2d At(double parameter) => FixedU ? new(Coordinate, parameter) : new(parameter, Coordinate);
    }

    private static MixedRimRail ReadRimRail(MixedCornerRoundSupport round, bool common)
    {
        var fixedU = round.CommonRail is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        var minimum = round.CommonRail is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
        var box = round.Surface.ActiveSurfaceBounds;
        var axis = fixedU ? box.U : box.V;
        var value = minimum == common ? axis.Min : axis.Max;
        var curve = fixedU ? round.Surface.CreateIsoCurveAtU(value) : round.Surface.CreateIsoCurveAtV(value);
        return new(curve, fixedU, value);
    }

    private static bool TryReadOriginalRimSide(Brep body, MixedCornerSideRoles roles, BrepFaceId face,
        double contact, double tolerance, CancellationToken cancellationToken, out CoonsCornerSide side)
    {
        side = default;
        var edge = body.GetEdge(roles.SideEdge);
        var from = edge.StartVertex == roles.Vertex ? edge.Interval.Min : edge.Interval.Max;
        if (!edge.Interval.Contains(contact) || from == contact || ReadMixedCornerEdgeSpline(edge) is not { } source)
            return false;
        foreach (var use in body.GetRadialEdgeUses(roles.SideEdge))
        {
            if (use.Face != face)
                continue;
            var support = body.GetFace(face);
            var trim = body.GetLoop(support.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            var uv = BrepCurveGeometry.ReadExactAffineSpline(trim, new(trim.DomainStart, trim.DomainEnd));
            if (uv is null)
                return false;
            var interval = new ParameterInterval(from, contact);
            side = SliceRimSide(source, uv.Reparameterize(edge.Interval), support.Surface, interval, from > contact, isFaceSide: true);
            return side.Boundary.TryBoundLiftGap(side.Support!.ParameterCurve, support.Surface, out var error,
                resolution: tolerance / 8, sufficientBound: tolerance, cancellationToken: cancellationToken) && error <= tolerance;
        }
        return false;
    }

    private static CoonsCornerSide SliceRimSide(BSplineCurve curve, BSplineCurve uv, BSplineSurface support,
        ParameterInterval interval, bool reverse, bool isFaceSide)
    {
        var spatial = curve.Extract(interval);
        var trace = uv.Extract(interval);
        return reverse
            ? new(spatial.Reverse(), new(support, trace.Reverse()), isFaceSide)
            : new(spatial, new(support, trace), isFaceSide);
    }
}
