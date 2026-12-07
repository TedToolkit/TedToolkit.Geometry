// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/step_seam.rs::seam_into_widest_gap and the closed angular window in surface/step_window.rs.

namespace TedToolkit.Geometry;

/// <summary>A seam selection for one closed direction of an analytic surface.</summary>
/// <param name="Angle">The selected angle in radians in [0, 2π), or null when the original seam is kept.</param>
/// <param name="Gap">The uncovered angular interval in radians. Its maximum can extend beyond one turn.</param>
public readonly record struct ClosedSurfaceSeam(double? Angle, ParameterInterval? Gap);

/// <summary>An analytic support with its chosen sweep seam and optional torus tube seam.</summary>
/// <param name="Surface">The support with its angular origin rotated to the selected sweep seam.</param>
/// <param name="Sweep">The seam about the axis, measured from the input support's angular origin.</param>
/// <param name="Tube">The torus tube seam measured from the outer equator, or null for other kinds.</param>
public readonly record struct SurfaceSeamPlacement(ISurface3d Surface, ClosedSurfaceSeam Sweep, ClosedSurfaceSeam? Tube);

/// <summary>Chooses the chart seams of full-turn analytic surfaces from their directed boundaries.</summary>
public static class SurfaceSeams
{
    /// <summary>Places each seam halfway through the angle its face leaves uncovered.</summary>
    /// <param name="surface">The cylinder, cone, sphere, ring torus, or planar-profile revolution.</param>
    /// <param name="loops">The spatial boundary loops traversed with the face on the left. Empty is valid for a whole sphere or torus.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for the boundary and seam point.</param>
    /// <param name="seamPoint">A point specifying the seam when the boundary spans a full turn in that direction.</param>
    /// <returns>The reparameterized analytic surface and the seam angles and gaps.</returns>
    /// <remarks>The sweep changes the surface's angular origin and preserves its point set. The tube selection
    /// supplies the upper end of the torus's unwrapped tube interval [angle - 2π, angle].</remarks>
    /// <exception cref="ArgumentNullException">The surface or loops are null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArgumentException">The loops cannot be measured or a supplied seam point has no required angular direction.</exception>
    /// <exception cref="NotSupportedException">The support or revolution profile does not define a supported angular chart.</exception>
    /// <exception cref="ArithmeticException">The boundary or its coordinate transformation exceeds the finite range.</exception>
    public static SurfaceSeamPlacement PlaceInWidestGap(ISurface3d surface, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops,
        double tolerance = 1e-7, Point3d? seamPoint = null)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(loops);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (seamPoint is { IsFinite: false })
            throw new ArgumentException("The seam point must be finite.", nameof(seamPoint));

        var frame = surface switch
        {
            CylinderSurface3d cylinder => cylinder.Frame,
            ConeSurface3d cone => cone.Frame,
            SphereSurface3d sphere => sphere.Frame,
            TorusSurface3d torus => torus.Frame,
            PlacedRevolutionSurface3d revolution => ReadRevolutionFrame(revolution, tolerance),
            _ => throw new NotSupportedException("This surface has no supported full-turn angular chart."),
        };
        if (loops.Count == 0 && surface is not (SphereSurface3d or TorusSurface3d))
            throw new ArgumentException("Supply boundary loops for this surface.", nameof(loops));
        var measuringSurface = surface is TorusSurface3d { TubeStartRadians: not 0 } phased
            ? new TorusSurface3d(phased.Frame, phased.MajorRadius, phased.MinorRadius) : surface;
        if (!SurfaceBoundaryExtent.TryReadPeriodicCoverage(measuringSurface, loops, tolerance, out var u, out var v))
            throw new ArgumentException("The boundary does not have a measurable periodic window.", nameof(loops));

        var sweepCoverage = surface is PlacedRevolutionSurface3d { ProfileParameterFirst: true } ? v : u;
        var local = sweepCoverage is null || surface is TorusSurface3d && v is null ? ReadLocalSeamPoint() : null;
        var sweep = Place(sweepCoverage, local is { } point ? new(point.X, point.Y) : null, "axis");
        ClosedSurfaceSeam? tube = null;
        if (surface is TorusSurface3d ring)
        {
            var at = local is { } p ? new Point2d(double.Hypot(p.X, p.Y) - ring.MajorRadius, p.Z) : (Point2d?)null;
            tube = Place(v, at, "tube center circle");
        }

        if (sweep.Angle is not { } angle)
            return new(surface, sweep, tube);
        var x = SeamDirection(angle, local is { } atSweep && sweep.Gap is null ? new(atSweep.X, atSweep.Y) : null);
        if (!Frame3d.TryReadOrthonormalAxes(frame.Origin, x, frame.ZAxis.Cross(x), out var turned))
            throw new ArithmeticException("The selected seam does not define a finite surface frame.");
        var support = surface switch
        {
            CylinderSurface3d cylinder => new CylinderSurface3d(turned, cylinder.Radius),
            ConeSurface3d cone => new ConeSurface3d(turned, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereSurface3d sphere => new SphereSurface3d(turned, sphere.Radius),
            TorusSurface3d torus => new TorusSurface3d(turned, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
            PlacedRevolutionSurface3d revolution => (ISurface3d)new PlacedRevolutionSurface3d(revolution.Profile, revolution.AxisOrigin,
                revolution.AxisDirection, Transform3d.CreateAlignment(Transform3d.FromFrame(frame), Transform3d.FromFrame(turned))
                    .Then(revolution.Placement), revolution.ProfileParameterFirst),
            _ => surface,
        };
        return new(support, sweep, tube);

        Vector3d SeamDirection(double turn, Point2d? radial)
        {
            if (radial is { } r)
            {
                var vector = frame.XAxis.Scale(r.X).Add(frame.YAxis.Scale(r.Y));
                if (!vector.TryNormalizeDirection(out var direction))
                    throw new ArithmeticException("The seam direction cannot be normalized.");
                return direction;
            }
            var quarter = Math.PI / 2;
            var quadrant = (int)Math.Round(turn / quarter, MidpointRounding.AwayFromZero);
            var (sin, cos) = Math.SinCos(turn - quadrant * quarter);
            var (a, b) = (quadrant % 4) switch
            {
                1 => (-sin, cos),
                2 => (-cos, -sin),
                3 => (sin, -cos),
                _ => (cos, sin),
            };
            return frame.XAxis.Scale(a).Add(frame.YAxis.Scale(b));
        }

        ClosedSurfaceSeam Place(ParameterInterval? coverage, Point2d? point, string from)
        {
            if (coverage is { } interval)
            {
                var start = Wrap(interval.Max);
                var width = Math.Tau - interval.Length;
                return new(Wrap(start + width / 2), new(start, start + width));
            }
            if (point is not { } at)
                return default;
            if (!(double.Hypot(at.X, at.Y) > tolerance))
                throw new ArgumentException($"The seam point is within tolerance of the {from}.", nameof(seamPoint));
            return new(Wrap(Math.Atan2(at.Y, at.X)), null);
        }

        Point3d? ReadLocalSeamPoint()
        {
            if (seamPoint is not { } point)
                return null;
            if (surface is PlacedRevolutionSurface3d revolution && !revolution.Placement.TryInverseTransform(point, out point))
                throw new NotSupportedException("The revolution placement has no finite inverse.");
            return frame.ToLocal(point);
        }

        static double Wrap(double value)
        {
            var wrapped = PeriodicParameterMath.PositiveRemainder(value, Math.Tau);
            return wrapped >= Math.Tau ? 0 : wrapped;
        }
    }

    private static Frame3d ReadRevolutionFrame(PlacedRevolutionSurface3d revolution, double tolerance)
    {
        var origin = revolution.AxisOrigin;
        var axis = revolution.UnitAxis;
        var profile = revolution.Profile;
        var sample = profile is Line3d ? 0 : revolution.ProfileDomain.Midpoint;
        var offset = profile.Evaluate(sample).OffsetFrom(origin);
        var radial = offset.Subtract(axis.Scale(offset.Dot(axis)));
        if (!(radial.Length > tolerance))
            throw new ArgumentException("The profile's midpoint is on the revolution axis.", nameof(revolution));
        if (!Frame3d.TryCreateFromStep(origin, axis, radial, out var frame))
            throw new ArithmeticException("The revolution's angular chart is degenerate.");
        if (profile is Line3d line)
        {
            if (Math.Abs(line.Direction.Dot(frame.YAxis)) > 64 * (double.BitIncrement(1d) - 1) * line.Direction.Length)
                throw new NotSupportedException("The generating line is not in a plane through the axis.");
        }
        else
        {
            if (!CertifiedCurveSegments.TryReadProfile(profile, revolution.ProfileDomain, out var nets))
                throw new NotSupportedException("The generating profile has no supported curve hull.");
            var normal = new RoundedVector3d(frame.YAxis);
            var anchor = new RoundedVector3d(origin);
            foreach (var net in nets)
                foreach (var control in net)
                {
                    var distance = (control.Project() - anchor).Dot(normal).Magnitude;
                    var roundoff = 64 * (double.BitIncrement(1d) - 1) * Math.Max(1, origin.MaximumMagnitude + offset.Length);
                    if (!(distance <= tolerance + roundoff))
                        throw new NotSupportedException("The generating profile is not in a plane through the axis.");
                }
        }
        return frame;
    }
}
