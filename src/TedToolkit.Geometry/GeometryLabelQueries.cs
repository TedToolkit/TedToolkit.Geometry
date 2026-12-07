// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts eval/label.rs.

namespace TedToolkit.Geometry;

/// <summary>A geometry definition's own parameter interval, with an optional repeating period.</summary>
/// <param name="Minimum">The lower endpoint, or negative infinity when it has no finite bound.</param>
/// <param name="Maximum">The upper endpoint, or positive infinity when it has no finite bound.</param>
/// <param name="Period">The repeating period, or null for an ordinary interval.</param>
public readonly record struct NaturalParameterRange(double Minimum, double Maximum, double? Period = null);

/// <summary>Queries the parameterization of a geometry label separately from an attached form.</summary>
public static class GeometryLabelQueries
{
    private static readonly NaturalParameterRange Unbounded = new(double.NegativeInfinity, double.PositiveInfinity);
    private static readonly NaturalParameterRange Angular = new(0, Math.Tau, Math.Tau);

    /// <summary>Gets the natural interval of a curve in the curve's own parameter units.</summary>
    public static NaturalParameterRange GetCurveDomain(ICurve3d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return curve switch
        {
            Circle3d or Ellipse3d => Angular,
            SurfaceIntersectionCurve3d intersection => GetCurveDomain(intersection.Leader),
            _ => new(curve.DomainStart, curve.DomainEnd),
        };
    }

    /// <summary>Gets the natural U and V ranges of the supplied analytic or spline definition.</summary>
    /// <returns>The two ranges, or null for a definition without a supported natural chart.</returns>
    public static (NaturalParameterRange U, NaturalParameterRange V)? GetSurfaceDomain(ISurface3d surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return surface switch
        {
            PlanarSurface3d => (Unbounded, Unbounded),
            CylinderSurface3d => (Angular, Unbounded),
            ConeSurface3d cone => (Angular, ConeHeight(cone.RadiusAtOrigin, cone.HalfAngleRadians)),
            SphereSurface3d => (Angular, new(-Math.PI / 2, Math.PI / 2)),
            TorusSurface3d or ToroidalSurface3d => (Angular, Angular),
            BSplineSurface spline => (new(spline.DomainU.Start, spline.DomainU.End), new(spline.DomainV.Start, spline.DomainV.End)),
            HomogeneousBSplineSurface spline => (new(spline.DomainU.Start, spline.DomainU.End), new(spline.DomainV.Start, spline.DomainV.End)),
            PlacedRevolutionSurface3d { ProfileParameterFirst: true } r => (GetCurveDomain(r.Profile), Angular),
            PlacedRevolutionSurface3d r => (Angular, GetCurveDomain(r.Profile)),
            BallPatchSurface3d => (Unbounded, Unbounded),
            _ => null,
        };
    }

    /// <summary>Gets the natural ranges of a face label that uses an independent surface form.</summary>
    /// <returns>The labeled ranges, or null for a label without a readable natural chart.</returns>
    public static (NaturalParameterRange U, NaturalParameterRange V)? GetSurfaceDomain(IBrepFaceLabel label)
    {
        ArgumentNullException.ThrowIfNull(label);
        return label switch
        {
            BallPatchLabel => (Unbounded, Unbounded),
            CylinderFaceLabel => (Angular, Unbounded),
            ConeFaceLabel cone => (Angular, ConeHeight(cone.RadiusAtOrigin, cone.HalfAngleRadians)),
            SphereFaceLabel => (Angular, new(-Math.PI / 2, Math.PI / 2)),
            TorusFaceLabel => (Angular, Angular),
            RevolutionFaceLabel revolution => GetSurfaceDomain(revolution.Revolution),
            _ => null,
        };
    }

    private static NaturalParameterRange ConeHeight(double radiusAtOrigin, double halfAngleRadians)
    {
        var apex = -radiusAtOrigin / Math.Tan(halfAngleRadians);
        return halfAngleRadians > 0 ? new(apex, double.PositiveInfinity) : new(double.NegativeInfinity, apex);
    }

    /// <summary>Reads a face edge's interval in its curve label's parameters.</summary>
    /// <param name="label">The named curve, such as a circle or ellipse.</param>
    /// <param name="form">The optional underlying curve used for evaluation.</param>
    /// <param name="interval">The edge interval in the form, or in the label when the form is absent.</param>
    /// <returns>The interval in label parameters, or null when a required endpoint cannot be evaluated.</returns>
    /// <remarks>Angular intervals advance from the recovered start angle. Coincident angles represent one full turn.</remarks>
    public static ParameterInterval? GetCurveInterval(ICurve3d label, ICurve3d? form, ParameterInterval interval)
    {
        ArgumentNullException.ThrowIfNull(label);
        if (form is null || label is not (Circle3d or Ellipse3d))
            return interval;
        var (frame, radiusX, radiusY) = label switch
        {
            Circle3d circle => (circle.Frame, circle.Radius, circle.Radius),
            Ellipse3d ellipse => (ellipse.Frame, ellipse.XRadius, ellipse.YRadius),
            _ => default,
        };
        try
        {
            var a = AngleAt(interval.Min);
            var b = AngleAt(interval.Max);
            if (!double.IsFinite(a) || !double.IsFinite(b))
                return null;
            var sweep = WrapTurn(b - a);
            return new(a, a + (sweep <= 1e-12 ? Math.Tau : sweep));
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException)
        {
            return null;
        }

        double AngleAt(double parameter)
        {
            var (x, y) = frame.DropToPlane(form.Evaluate(parameter));
            return WrapTurn(Math.Atan2(y / radiusY, x / radiusX));
        }
    }

    /// <summary>Checks whether the form's normal opposes its analytic label at the modeled rectangle's midpoint.</summary>
    /// <returns>False when there is no form, or null when the outward comparison cannot be made.</returns>
    public static bool? GetFormTurn(ISurface3d label, ISurface3d? form, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(label);
        if (form is null)
            return false;
        if (!TryReadNormal(form, domain, out var point, out var normal))
            return null;
        var outward = label switch
        {
            CylinderSurface3d cylinder => Radial(cylinder.Frame, point),
            ConeSurface3d cone => Radial(cone.Frame, point),
            SphereSurface3d sphere => point.OffsetFrom(sphere.Frame.Origin),
            BallPatchSurface3d ball => point.OffsetFrom(ball.Label.Center),
            TorusSurface3d torus => TubeOutward(torus.Frame, point, torus.MajorRadius),
            ToroidalSurface3d torus => TubeOutward(torus.Frame, point, torus.MajorRadius),
            _ => default,
        };
        return Compare(normal, outward);
    }

    /// <summary>Checks whether a form's normal opposes the outward normal of its face label.</summary>
    /// <returns>False when there is no form, or null when the outward comparison cannot be made.</returns>
    public static bool? GetFormTurn(IBrepFaceLabel label, ISurface3d? form, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(label);
        if (form is null)
            return false;
        if (!TryReadNormal(form, domain, out var point, out var normal))
            return null;
        var outward = label switch
        {
            CylinderFaceLabel cylinder => Radial(cylinder.Frame, point),
            ConeFaceLabel cone => Radial(cone.Frame, point),
            SphereFaceLabel sphere => point.OffsetFrom(sphere.Frame.Origin),
            BallPatchLabel ball => point.OffsetFrom(ball.Center),
            TorusFaceLabel torus => TubeOutward(torus.Frame, point, torus.MajorRadius),
            _ => default,
        };
        return Compare(normal, outward);
    }

    private static double WrapTurn(double angle)
    {
        var wrapped = angle % Math.Tau;
        return wrapped < 0 ? wrapped + Math.Tau : wrapped;
    }

    private static Vector3d Radial(Frame3d frame, Point3d point)
    {
        var offset = point.OffsetFrom(frame.Origin);
        var axis = frame.ZAxis;
        return offset.Subtract(axis.Scale(offset.Dot(axis)));
    }

    private static Vector3d TubeOutward(Frame3d frame, Point3d point, double majorRadius)
    {
        var radial = Radial(frame, point);
        return radial.TryGetLengthAndDirection(out var radius, out var direction) && radius > 1e-9
            ? point.OffsetFrom(frame.Origin.Along(direction, majorRadius)) : default;
    }

    private static bool? Compare(Vector3d normal, Vector3d outward)
    {
        var alignment = normal.Dot(outward);
        return double.IsFinite(alignment) && alignment != 0 ? alignment < 0 : null;
    }

    private static bool TryReadNormal(ISurface3d form, Bounds2d domain, out Point3d point, out Vector3d normal)
    {
        point = default;
        normal = default;
        if (!domain.IsValid || !domain.Min.IsFinite || !domain.Max.IsFinite)
            return false;
        try
        {
            var (position, du, dv) = form.EvaluateWithDerivatives(domain.U.Midpoint, domain.V.Midpoint);
            point = position;
            normal = du.Cross(dv);
            return point.IsFinite && normal.IsFinite;
        }
        catch (Exception exception) when (exception is ArgumentException or ArithmeticException)
        {
            return false;
        }
    }
}
