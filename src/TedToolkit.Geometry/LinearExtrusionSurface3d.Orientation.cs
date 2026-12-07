// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_extrusion/p1.rs::classify, curve/curve/p5.rs::is_linear,
// curve/curve/p6.rs::is_planar and nurbs/b_spline_curve/p3.rs::is_on_plane.

namespace TedToolkit.Geometry;

/// <summary>The geometric relation of an extrusion's bounded profile to its sweep direction.</summary>
public enum LinearExtrusionProfileOrientation
{
    /// <summary>The profile has no supported exact spline form for this classification.</summary>
    Undetermined,
    /// <summary>The profile lies on a line to the classification tolerances.</summary>
    Linear,
    /// <summary>The profile is not planar to the classification tolerance.</summary>
    Nonplanar,
    /// <summary>The sweep is normal to the profile's plane and a section normal to the sweep contains the profile.</summary>
    Perpendicular,
    /// <summary>The sweep direction lies in the profile's plane.</summary>
    Coplanar,
    /// <summary>The profile is planar and the sweep is oblique, or a nearly normal sweep fails the section plane check.</summary>
    Independent,
}

/// <summary>The profile classification and its reference geometry when computed.</summary>
/// <param name="Orientation">The type of the profile relative to the sweep.</param>
/// <param name="ReferencePoint">A point on the fitted line or the center of the profile's oriented bounds.</param>
/// <param name="ReferenceDirection">The unit line direction or reference plane normal. Absent if the profile could not be classified.</param>
public readonly record struct LinearExtrusionProfileClassification(LinearExtrusionProfileOrientation Orientation,
    Point3d? ReferencePoint = null, Vector3d? ReferenceDirection = null);

public sealed partial class LinearExtrusionSurface3d
{
    private const double ExtrusionAngularTolerance = 1e-4 * (Math.PI / 180);

    /// <summary>Classifies the bounded profile geometrically relative to the extrusion direction.</summary>
    /// <param name="interval">A finite interval of positive width in the original profile parameters. Full circles and ellipses are periodic.</param>
    /// <param name="cancellationToken">Cancels the classification.</param>
    /// <returns>The classification and its line or plane witness, when available.</returns>
    /// <remarks>Uses SolidCore's sampled line test, followed by the oriented control bounds for planarity. A
    /// nearly perpendicular result also requires the control polygon to lie in the plane normal to the sweep
    /// through the profile point at 45.678% of the interval. Angular and hyperbolic profiles use an exact rational control polygon
    /// for this geometric classification. Profiles with no exact supported spline are undetermined.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The interval is invalid or outside the profile.</exception>
    /// <exception cref="ArithmeticException">A position, direction, or basis exceeds the finite range.</exception>
    /// <exception cref="OperationCanceledException">The classification was canceled.</exception>
    public LinearExtrusionProfileClassification ClassifyProfile(ParameterInterval interval, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(interval.Length > 0 && double.IsFinite(interval.Length)) || !IsWithinProfileRange(interval))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var angular = TryReadAngularProfile(interval, out var arc);
        var profile = angular ? arc.ToBSplineCurve() : Profile is Hyperbola3d hyperbola
            ? hyperbola.WithDomain(interval).ToBSplineCurve() : TryReadSplineProfile(interval);
        if (profile is null)
            return default;

        var centerSample = Profile.Evaluate(interval.Evaluate(.45678));
        var tolerance = ReadProfileClassificationTolerance(Profile.Evaluate(interval.Min), centerSample);
        var splineDomain = new ParameterInterval(profile.DomainStart, profile.DomainEnd);
        if (TryClassifyProfileLine(profile, splineDomain, tolerance, cancellationToken, out var anchor, out var tangent))
            return new(LinearExtrusionProfileOrientation.Linear, anchor, tangent);

        cancellationToken.ThrowIfCancellationRequested();
        var box = profile.GetOrientedControlBounds();
        var planar = box.IsPlanar(out var center, out var planeNormal, out var deviation, tolerance);
        if (!center.IsFinite || !double.IsFinite(deviation) || !planeNormal.TryNormalizeDirection(out var normal))
            throw new ArithmeticException("The profile plane exceeds the finite range.");
        if (!planar)
            return new(LinearExtrusionProfileOrientation.Nonplanar, center, normal);
        if (!TranslationPerUnit.TryNormalizeDirection(out var sweep))
            throw new ArithmeticException("The sweep direction cannot be represented.");

        var angle = Math.Atan2(normal.Cross(sweep).Length, Math.Abs(normal.Dot(sweep)));
        var orientation = LinearExtrusionProfileOrientation.Independent;
        if (angle <= ExtrusionAngularTolerance)
        {
            var onPlane = true;
            foreach (var point in profile.ControlPoints)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (Math.Abs(point.OffsetFrom(centerSample).Dot(sweep)) < tolerance)
                    continue;
                onPlane = false;
                break;
            }
            if (onPlane)
                orientation = LinearExtrusionProfileOrientation.Perpendicular;
        }
        else if (Math.PI / 2 - angle <= ExtrusionAngularTolerance)
            orientation = LinearExtrusionProfileOrientation.Coplanar;
        return new(orientation, center, normal);
    }

    private static double ReadProfileClassificationTolerance(Point3d start, Point3d middle) =>
        1e-10 + 1e-10 * start.MaximumMagnitude + 1e-10 * middle.MaximumMagnitude;

    private static bool TryClassifyProfileLine(BSplineCurve profile, ParameterInterval interval, double tolerance,
        CancellationToken cancellationToken, out Point3d origin, out Vector3d direction)
    {
        origin = default;
        direction = default;
        if (profile.ControlPoints.Length == 2)
        {
            var (point, derivative) = profile.EvaluateWithDerivative(interval.Min);
            origin = point;
            return derivative.TryGetLengthAndDirection(out var speed, out direction) && speed > tolerance;
        }

        origin = profile.Evaluate(interval.Min);
        var chord = profile.Evaluate(interval.Max).OffsetFrom(origin);
        if (chord.Length < tolerance)
            chord = profile.Evaluate(interval.Evaluate(.38)).OffsetFrom(origin);
        if (chord.Length < tolerance)
            chord = profile.Evaluate(interval.Evaluate(.62)).OffsetFrom(origin);
        if (chord.Length < tolerance || !chord.TryUnitize(out direction))
            return false;

        var minimumCosine = Math.Cos(Math.PI / 180);
        for (var i = 1; i <= 9; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (point, derivative) = profile.EvaluateWithDerivative(interval.Evaluate(i / 9d));
            if (point.OffsetFrom(origin).Cross(direction).Length > tolerance)
                return false;
            if (derivative.TryGetLengthAndDirection(out var speed, out var unit) &&
                speed > Line3d.EffectiveZero && Math.Abs(unit.Dot(direction)) < minimumCosine)
                return false;
        }
        return true;
    }
}
