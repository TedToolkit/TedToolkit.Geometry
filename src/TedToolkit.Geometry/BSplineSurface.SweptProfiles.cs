// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_CreateSrfExtrudeCrv and N_CreateRevolvedSrf in NL_SrfCommon.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Creates a tensor-product extrusion of a spline profile.</summary>
    /// <param name="profile">The base profile. Its active interval becomes the transverse domain.</param>
    /// <param name="displacement">The finite displacement from the base profile to the far edge.</param>
    /// <param name="axis">The surface axis along which the translated profiles are joined.</param>
    /// <returns>A spline that is linear along the extrusion axis on the unit interval.</returns>
    /// <exception cref="ArgumentNullException">The profile is null.</exception>
    /// <exception cref="ArgumentException">The profile has a full interior knot break or the displacement is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The extrusion axis is invalid.</exception>
    /// <exception cref="ArithmeticException">The control net cannot be represented.</exception>
    public static BSplineSurface CreateExtrusion(BSplineCurve profile, Vector3d displacement,
        SurfaceParameterAxis axis = SurfaceParameterAxis.U)
    {
        ArgumentNullException.ThrowIfNull(profile);
        if (!displacement.IsFinite)
            throw new ArgumentException("The extrusion displacement must be finite.", nameof(displacement));
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        return BuildExtrusion(profile, displacement, new(0, 1), axis);
    }

    /// <summary>Creates an exact spline extrusion in its physical parameter coordinates.</summary>
    /// <param name="profile">The spline at V equal to zero. Its active interval becomes the U domain.</param>
    /// <param name="translationPerUnit">The finite displacement for a unit increase in V.</param>
    /// <param name="interval">The finite extrusion interval of positive width, including either sign of V.</param>
    /// <exception cref="ArgumentNullException">The profile is null.</exception>
    /// <exception cref="ArgumentException">The profile has a full interior knot break or the translation is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The extrusion interval is invalid.</exception>
    /// <exception cref="ArithmeticException">The control net cannot be represented.</exception>
    public static BSplineSurface CreateParameterizedExtrusion(BSplineCurve profile, Vector3d translationPerUnit,
        ParameterInterval interval)
    {
        ArgumentNullException.ThrowIfNull(profile);
        if (!translationPerUnit.IsFinite)
            throw new ArgumentException("The extrusion translation must be finite.", nameof(translationPerUnit));
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        return BuildExtrusion(profile, translationPerUnit, interval, SurfaceParameterAxis.V);
    }

    private static BSplineSurface BuildExtrusion(BSplineCurve profile, Vector3d translation, ParameterInterval interval,
        SurfaceParameterAxis axis)
    {
        var curve = PrepareSweptProfile(profile);
        var count = curve.ControlPoints.Length;
        var points = new Point3d[checked(2 * count)];
        var weights = curve.Weights.IsEmpty ? [] : new double[points.Length];
        for (var j = 0; j < count; j++)
        {
            var first = axis == SurfaceParameterAxis.U ? j : 2 * j;
            var last = axis == SurfaceParameterAxis.U ? j + count : first + 1;
            var point = curve.ControlPoints[j];
            points[first] = interval.Min == 0 ? point : DisplaceOffsetPoint(point, translation, interval.Min);
            points[last] = DisplaceOffsetPoint(point, translation, interval.Max);
            if (weights.Length != 0)
                weights[first] = weights[last] = curve.Weights[j];
        }

        ReadOnlySpan<double> linear = [interval.Min, interval.Min, interval.Max, interval.Max];
        return axis == SurfaceParameterAxis.U
            ? new BSplineSurface(1, curve.Degree, points, linear, curve.Knots, weights)
            : new BSplineSurface(curve.Degree, 1, points, curve.Knots, linear, weights);
    }

    /// <summary>Creates an exact bilinear spline of a rectangular plane in its physical parameter coordinates.</summary>
    /// <param name="frame">The origin and in-plane U and V axes.</param>
    /// <param name="domain">A finite rectangle of positive area in those coordinates.</param>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A corner exceeds double precision.</exception>
    public static BSplineSurface CreatePlanePatch(Frame3d frame, Bounds2d domain)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        var (min, max) = (domain.Min, domain.Max);
        Span<Point3d> controls = [frame.ToWorld(new Point3d(min.X, min.Y, 0)), frame.ToWorld(new Point3d(min.X, max.Y, 0)),
            frame.ToWorld(new Point3d(max.X, min.Y, 0)), frame.ToWorld(new Point3d(max.X, max.Y, 0))];
        foreach (var point in controls)
            if (!point.IsFinite)
                throw new ArithmeticException("The plane corner exceeds the finite coordinate range.");
        return new BSplineSurface(1, 1, controls, [min.X, min.X, max.X, max.X], [min.Y, min.Y, max.Y, max.Y]);
    }

    /// <summary>Creates a rational spline surface by revolving a spline profile about a spatial axis.</summary>
    /// <param name="profile">The profile at the start of the sweep. Its active interval becomes the V domain.</param>
    /// <param name="axisPoint">A finite point on the axis.</param>
    /// <param name="axisDirection">A finite nonzero axis direction. Rotation follows the right-hand rule.</param>
    /// <param name="sweepRadians">A finite angle reduced to a positive sweep. Whole turns and angles within 1e-6 degrees of zero produce a full turn.</param>
    /// <param name="angularDegree">The rational spline representation of the circular U direction.</param>
    /// <returns>The revolved surface, with profile controls within 1e-7 model units of the axis placed on it.</returns>
    /// <exception cref="ArgumentNullException">The profile is null.</exception>
    /// <exception cref="ArgumentException">The axis is invalid, or the profile has a full interior break or lies entirely on the axis.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The sweep or angular degree is invalid.</exception>
    /// <exception cref="ArithmeticException">A resulting control or weight exceeds double precision.</exception>
    public static BSplineSurface CreateRevolution(BSplineCurve profile, Point3d axisPoint, Vector3d axisDirection,
        double sweepRadians, CircularSplineDegree angularDegree = CircularSplineDegree.Quadratic) =>
        BuildRevolution(profile, axisPoint, axisDirection, sweepRadians, angularDegree, null);

    internal static BSplineSurface CreateRevolutionSector(BSplineCurve profile, Frame3d axis, ParameterInterval angles) =>
        BuildRevolution(profile, axis.Origin, axis.ZAxis, angles.Length * (Math.PI / 180), CircularSplineDegree.Quadratic, angles.Min);

    private static BSplineSurface BuildRevolution(BSplineCurve profile, Point3d axisPoint, Vector3d axisDirection,
        double sweepRadians, CircularSplineDegree angularDegree, double? sectorStartDegrees)
    {
        ArgumentNullException.ThrowIfNull(profile);
        if (!axisPoint.IsFinite)
            throw new ArgumentException("An axis point must be finite.", nameof(axisPoint));
        if (!axisDirection.TryNormalizeDirection(out var direction))
            throw new ArgumentException("An axis direction must be finite and nonzero.", nameof(axisDirection));
        if (!double.IsFinite(sweepRadians))
            throw new ArgumentOutOfRangeException(nameof(sweepRadians));
        var curve = PrepareSweptProfile(profile);
        var sweep = sectorStartDegrees.HasValue ? sweepRadians : NormalizeRevolutionSweep(sweepRadians);
        var angular = new CircularArc3d(new Circle3d(Frame3d.Identity, 1), 0, sweep).ToBSplineCurve(angularDegree);
        var start = sectorStartDegrees.GetValueOrDefault() % 360;
        var (sinStart, cosStart) = double.SinCosPi(start / 180);
        Span<Vector2d> rotation = stackalloc Vector2d[angular.ControlPoints.Length];
        for (var i = 0; i < rotation.Length; i++)
        {
            var angle = angular.ControlPoints[i];
            rotation[i] = new(angle.X * cosStart - angle.Y * sinStart, angle.X * sinStart + angle.Y * cosStart);
        }
        var count = curve.ControlPoints.Length;
        var points = new Point3d[checked(angular.ControlPoints.Length * count)];
        var weights = new double[points.Length];
        var axis = ScaledVector3d.From(direction);
        var axisOrigin = new ScaledVector3d(ScaledNumber.From(axisPoint.X), ScaledNumber.From(axisPoint.Y), ScaledNumber.From(axisPoint.Z));
        var minimumRadius = ScaledNumber.From(sectorStartDegrees.HasValue ? 0 : 1e-7);
        var hasRadius = false;
        for (var j = 0; j < count; j++)
        {
            var point = curve.ControlPoints[j];
            var relative = PositionOffset(point, axisPoint);
            var axial = axis.Scale(relative.Dot(axis));
            var center = axisOrigin.Add(axial);
            var radial = relative.Subtract(axial);
            var hasLocalRadius = !radial.IsZero && !IsShorter(radial.Length, minimumRadius);
            if (!hasLocalRadius)
                radial = default;
            var transverse = axis.Cross(radial);
            hasRadius |= hasLocalRadius;
            var profileWeight = curve.Weights.IsEmpty ? 1 : curve.Weights[j];
            for (var i = 0; i < rotation.Length; i++)
            {
                var endOfTurn = i == rotation.Length - 1 && sweep == Math.Tau;
                var angle = endOfTurn ? rotation[0] : rotation[i];
                var k = i * count + j;
                points[k] = hasLocalRadius && start == 0 && (i == 0 || endOfTurn)
                    ? point : center.Add(radial.Scale(ScaledNumber.From(angle.X)))
                        .Add(transverse.Scale(ScaledNumber.From(angle.Y))).ToVector().AsPoint();
                weights[k] = profileWeight * angular.Weights[i];
                if (!points[k].IsFinite || !(weights[k] > 0 && double.IsFinite(weights[k])))
                    throw new ArithmeticException("The revolved control net exceeds the finite coordinate or weight range.");
            }
        }
        if (!hasRadius)
            throw new ArgumentException("The profile lies on the revolution axis.", nameof(profile));
        return new BSplineSurface(angular.Degree, curve.Degree, points, angular.Knots, curve.Knots, weights);
    }

    private static double NormalizeRevolutionSweep(double radians)
    {
        const double angularTolerance = (1e-6 * Math.PI) / 180;
        var sweep = radians % Math.Tau;
        if (sweep < 0)
            sweep += Math.Tau;
        return sweep < angularTolerance || Math.Tau - sweep < angularTolerance ? Math.Tau : sweep;
    }

    private static BSplineCurve PrepareSweptProfile(BSplineCurve profile)
    {
        var curve = profile.Extract(new(profile.DomainStart, profile.DomainEnd));
        for (var i = curve.Degree + 1; i < curve.ControlPoints.Length; i++)
            if (curve.Knots[i] == curve.Knots[i - curve.Degree])
                throw new ArgumentException("A swept surface profile must have no full interior knot break.", nameof(profile));
        return curve;
    }
}
