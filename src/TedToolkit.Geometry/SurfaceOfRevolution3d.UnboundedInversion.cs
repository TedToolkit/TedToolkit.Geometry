// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_revolution/p2.rs::step_inversion_unbounded and cone/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceOfRevolution3d
{
    /// <summary>Finds the STEP coordinates of a point on the underlying revolution before clipping its window.</summary>
    /// <param name="point">The finite model-space point to invert.</param>
    /// <param name="inversion">The coordinates and pole or sweep-seam classification on success.</param>
    /// <param name="distanceTolerance">The finite positive model-space tolerance.</param>
    /// <returns>Whether a point on the underlying support meets the tolerance.</returns>
    /// <remarks>The result can be outside <see cref="StepDomain"/>. The search includes both sides of a cone's apex
    /// and continues meridian line generators along their supporting line. A spline generator uses its own active
    /// domain, including any part omitted by the surface's window. An axial point has no unique sweep angle.</remarks>
    /// <exception cref="ArgumentException">The point is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry exceeds the available precision.</exception>
    public bool TryInvertStepPointUnbounded(Point3d point, out RevolutionStepInversion inversion, double distanceTolerance = 1e-8)
    {
        var local = ReadInversionTarget(point, distanceTolerance, out var radialDistance);
        if (_profile is { } profile && !IsMeridian(profile))
            return new SurfaceOfRevolution3d(Frame, profile).TryInvertStepPoint(point, out inversion, distanceTolerance);

        inversion = default;
        var axial = radialDistance < EffectiveZero * (1 + point.MaximumMagnitude);
        var longitude = ReadSweepAngle(local.X, local.Y);
        var meridian = new Point3d(radialDistance, 0, local.Z);
        if (!TryInvertUnboundedMeridian(meridian, distanceTolerance, out var v, out var witness))
        {
            meridian = new(-radialDistance, 0, local.Z);
            if (axial || !TryInvertUnboundedMeridian(meridian, distanceTolerance, out v, out witness))
                return false;
            longitude = ReadSweepAngle(-local.X, -local.Y);
        }

        var sweep = _circularProfile && _firstRadius == 0 ? new ParameterInterval(0, 360) : StepDomain.U;
        var u = sweep.Min;
        var seam = false;
        if (!axial)
        {
            var inside = sweep.ContainsPeriodic(longitude, 360, out var match);
            u = !inside && match.Value < 0 ? match.Value + 360 : match.Value;
            seam = sweep.IsClosed(360) && sweep.IsOnPeriodicBoundary(u, 360, out _,
                distanceTolerance / radialDistance / RadiansPerDegree);
            if (seam && u > sweep.Midpoint)
                u = sweep.Min;
        }
        var (sin, cos) = SinCosDegrees(u);
        var evaluated = Rotate(witness.OffsetFrom(default), sin, cos).AsPoint();
        if (!evaluated.IsFinite || evaluated.OffsetFrom(local).Length > distanceTolerance)
            return false;
        var location = radialDistance < distanceTolerance ? RevolutionPointLocation.Pole
            : seam ? RevolutionPointLocation.USeam : RevolutionPointLocation.Interior;
        inversion = new(new(u, v), location);
        return true;
    }

    private bool TryInvertUnboundedMeridian(Point3d target, double tolerance, out double v, out Point3d witness)
    {
        if (_analyticLine is { } line)
        {
            var start = Frame.ToLocal(line.Start);
            var direction = Frame.ToLocal(line.End.OffsetFrom(line.Start));
            var length = direction.Length;
            v = target.OffsetFrom(start).Dot(direction.Divide(length)) / length;
            witness = start.Along(direction, v);
        }
        else if (_profile is { } spline)
        {
            var contacts = spline.SolvePoint(Frame.ToWorld(target), new(CurvePointQuery.Intersect, tolerance));
            if (contacts.Length == 0)
            {
                v = default;
                witness = default;
                return false;
            }
            v = contacts[0].Parameters.Min;
            witness = Frame.ToLocal(contacts[0].Point);
        }
        else
        {
            if (_circularProfile)
            {
                v = _firstRadius == 0 ? Math.Atan2(target.Z, target.X) / RadiansPerDegree
                    : ReadSweepAngle(target.X - _firstRadius, target.Z);
                if (_firstRadius == 0 && (v < -90 || v > 90))
                {
                    witness = default;
                    return false;
                }
            }
            else
            {
                var speed = double.Hypot(1, _radiusSlope);
                v = target.Z + (target.X - RadiusAt(target.Z)) * (_radiusSlope / speed) / speed;
            }
            Span<Vector3d> section = stackalloc Vector3d[1];
            ReadSection(v, section, SplineKnotSide.Right);
            witness = section[0].AsPoint();
        }
        return double.IsFinite(v) && witness.IsFinite && witness.OffsetFrom(target).Length <= tolerance;
    }

    private Point3d ReadInversionTarget(Point3d point, double distanceTolerance, out double radialDistance)
    {
        if (!point.IsFinite)
            throw new ArgumentException("The point must be finite.", nameof(point));
        if (!(distanceTolerance > 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        var local = Frame.ToLocal(point);
        radialDistance = double.Hypot(local.X, local.Y);
        if (!double.IsFinite(radialDistance) || !local.IsFinite)
            throw new ArithmeticException("The point in the revolution frame exceeds double precision.");
        return local;
    }
}
