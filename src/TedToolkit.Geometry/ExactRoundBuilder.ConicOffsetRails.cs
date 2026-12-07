// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the offset lift in offset/offset_geometry_creation.rs::offset_surface_rail.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

/// <summary>Represents one displaced contact rail and its same-parameter lift in the source round chart.</summary>
/// <param name="Curve">The rational spatial rail on the displaced support.</param>
/// <param name="RoundParameters">The constant-coordinate trim on the offset round.</param>
/// <param name="CertifiedDeviation">The upper bound on the lift error over the entire rail interval.</param>
public sealed record ExactConicRoundOffsetRail(BSplineCurve Curve, BSplineCurve2d RoundParameters, double CertifiedDeviation);

public static partial class ExactRoundBuilder
{
    /// <summary>Creates the two displaced contact rails of an exact plane-cylinder conic round.</summary>
    /// <param name="definition">The certified constant-radius round, with one plane and one cylindrical support.</param>
    /// <param name="form">The round's spline form in its original chart.</param>
    /// <param name="distance">The finite nonzero offset along the form's U-by-V normal.</param>
    /// <param name="planeRail">The rail on the displaced plane when certified.</param>
    /// <param name="cylinderRail">The rail on the displaced cylinder when certified.</param>
    /// <param name="tolerance">The finite positive distance tolerance for the lifts and supports, and the minimum remaining radius.</param>
    /// <returns>True when the original and moved rails are within tolerance of their supports and both moved rails match their offset lifts.</returns>
    /// <exception cref="ArgumentNullException">The definition or form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The offset distance or tolerance is invalid.</exception>
    public static bool TryCreateExactConicRoundOffsetRails(ExactRoundFaceLabel definition, BSplineSurface form, double distance,
        [NotNullWhen(true)] out ExactConicRoundOffsetRail? planeRail,
        [NotNullWhen(true)] out ExactConicRoundOffsetRail? cylinderRail, double tolerance = Brep.DefaultTolerance)
    {
        ArgumentNullException.ThrowIfNull(definition);
        ArgumentNullException.ThrowIfNull(form);
        RoundOffsetSupports.Validate(distance, tolerance);
        planeRail = cylinderRail = null;
        if (distance == 0 || definition.Class != ExactRoundClass.Conic || definition.NetKind != ExactRoundNetKind.BSpline ||
            (definition.First.Kind, definition.Second.Kind) is not
                ((BlendSupportKind.Plane, BlendSupportKind.Cylinder) or (BlendSupportKind.Cylinder, BlendSupportKind.Plane)))
            return false;

        try
        {
            if (CreateExactRoundOffsetSurface(definition, form, distance, tolerance) is not OffsetSurface3d offset)
                return false;
            var planeFirst = definition.First.Kind == BlendSupportKind.Plane;
            if (ReadRoundContact(planeFirst ? definition.First : definition.Second) is not { Surface: PlanarSurface3d plane } planeContact ||
                ReadRoundContact(planeFirst ? definition.Second : definition.First) is not { Surface: CylinderSurface3d cylinder } cylinderContact)
                return false;

            var bounds = form.ActiveSurfaceBounds;
            var alongV = definition.LeaderMap.Axis == SurfaceParameterAxis.V;
            var along = alongV ? bounds.V : bounds.U;
            var across = alongV ? bounds.U : bounds.V;
            var lower = ReadIsoCurve(across.Min);
            var upper = ReadIsoCurve(across.Max);
            var lowerBand = BSplineSurface.CreateRuledBand(lower, lower);
            var upperBand = BSplineSurface.CreateRuledBand(upper, upper);
            var lowPlane = OnSupport(lowerBand, plane, tolerance) && OnSupport(upperBand, cylinder, tolerance);
            var highPlane = OnSupport(upperBand, plane, tolerance) && OnSupport(lowerBand, cylinder, tolerance);
            if (lowPlane == highPlane)
                return false;

            var planeParameter = lowPlane ? across.Min : across.Max;
            var cylinderParameter = lowPlane ? across.Max : across.Min;
            var uv = MapToRound(along.Midpoint, planeParameter);
            var (_, du, dv) = form.EvaluateWithDerivatives(uv.X, uv.Y);
            var alignment = du.Cross(dv).Dot(plane.Normal);
            if (alignment == 0 || !double.IsFinite(alignment))
                return false;
            var planeDistance = Math.Sign(alignment) * distance;
            var radiusChange = -Math.Sign(planeContact.SignedOffset) * planeDistance;
            var cylinderRadius = cylinder.Radius - Math.Sign(cylinderContact.SignedOffset) * radiusChange;
            if (!(cylinderRadius > tolerance && double.IsFinite(cylinderRadius)))
                return false;

            var movedPlane = Transform3d.Identity.Translate(plane.Normal.Scale(planeDistance));
            var movedCylinder = Brep.CreateRadialScale(cylinder.Frame, cylinderRadius / cylinder.Radius);
            var planeCandidate = CertifyRail(lowPlane ? lower : upper, movedPlane, planeParameter,
                new PlanarSurface3d(movedPlane.Transform(plane.Origin), plane.AxisU, plane.AxisV));
            var cylinderCandidate = CertifyRail(lowPlane ? upper : lower, movedCylinder, cylinderParameter,
                new CylinderSurface3d(cylinder.Frame, cylinderRadius));
            if (planeCandidate is null || cylinderCandidate is null)
                return false;
            (planeRail, cylinderRail) = (planeCandidate, cylinderCandidate);
            return true;

            BSplineCurve ReadIsoCurve(double section) => alongV ? form.CreateIsoCurveAtU(section) : form.CreateIsoCurveAtV(section);
            Point2d MapToRound(double station, double section) => alongV ? new(section, station) : new(station, section);

            ExactConicRoundOffsetRail? CertifyRail(BSplineCurve source, Transform3d transform, double section, ISurface3d support)
            {
                if (!source.TryTransformAffineCertified(transform, out var spatial, out var transformError) || transformError > tolerance ||
                    !OnSupport(BSplineSurface.CreateRuledBand(spatial, spatial), support, tolerance) ||
                    !TryCertifyConicBoundaryLift(offset, spatial, along, section, alongV, tolerance, out var deviation))
                    return null;

                var parameters = new BSplineCurve2d(1, [MapToRound(along.Min, section), MapToRound(along.Max, section)],
                    [along.Min, along.Min, along.Max, along.Max]);
                return new(spatial, parameters, deviation);
            }
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }

        // Identical boundary rows embed the rail with its original knots and weights. The
        // support proof uses its coefficient hull and does not require a regular surface.
        static bool OnSupport(BSplineSurface band, ISurface3d support, double tolerance) =>
            band.IsWithinStripSupport(band.ActiveSurfaceBounds, support, deviation: 0, tolerance, default);
    }

    private static bool TryCertifyConicBoundaryLift(OffsetSurface3d surface, BSplineCurve rail, ParameterInterval along,
        double section, bool alongV, double tolerance, out double deviation)
    {
        deviation = 0;
        var origin = rail.Evaluate(along.Min);
        if (OffsetSurfaceBox.Create(surface, origin) is not { } box)
            return false;

        // The exact boundary map fixes one coordinate and gives the other the edge parameter.
        // Work on a closed knot cell so rounding an interval outside the chart cannot mask its derivatives.
        var spans = CurveTaylorSpan.ReadLiftCurve(rail, along, origin);
        var covered = along.Min;
        var bound = 0d;
        var remaining = 1 << 16;
        foreach (var span in spans)
        {
            var lower = Math.Max(along.Min, span.Domain.Min);
            var upper = Math.Min(along.Max, span.Domain.Max);
            if (lower < upper)
            {
                if (lower != covered || !Certify(span, lower, upper, 0))
                    return false;
                covered = upper;
            }
        }
        if (covered != along.Max)
            return false;

        deviation = bound;
        return true;

        bool Certify(CurveTaylorSpan span, double lower, double upper, int depth)
        {
            if (remaining-- <= 0)
                return false;
            var middle = lower + (upper - lower) * .5;
            if (!(lower < middle && middle < upper))
                return false;

            if (ReadLift(middle, middle, out var liftMid) && span.TryRead(middle, middle, out var railMid))
            {
                var difference = liftMid - railMid;
                var atMiddle = difference.Read(0);
                if (Length(atMiddle).Low > tolerance)
                    return false;
                if (ReadLift(new(lower, upper), middle, out var liftRange) && span.TryRead(lower, upper, out var railRange))
                {
                    var dt = Interval.Outward(lower - middle, upper - middle);
                    var second = (liftRange - railRange).Read(2);
                    var error = Length(atMiddle + difference.Read(1) * dt + second * dt.Square()).High;
                    if (error <= tolerance)
                    {
                        bound = Math.Max(bound, error);
                        return true;
                    }
                }
            }
            return depth < 52 && Certify(span, lower, middle, depth + 1) && Certify(span, middle, upper, depth + 1);
        }

        bool ReadLift(Interval interval, double middle, out IntervalTaylorVector lift)
        {
            IntervalTaylor variable = interval;
            variable[1] = 1;
            IntervalTaylor fixedCoordinate = (Interval)section;
            return alongV
                ? box.TryReadSplineWitness(new(fixedCoordinate, variable, default), new(section, middle), out lift)
                : box.TryReadSplineWitness(new(variable, fixedCoordinate, default), new(middle, section), out lift);
        }

        static Interval Length(Vector difference) => Vector.SquareRoot(difference.SquaredLength);
    }
}
