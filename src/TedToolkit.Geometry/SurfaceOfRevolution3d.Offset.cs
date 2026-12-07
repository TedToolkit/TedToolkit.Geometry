// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts analytic continuation in surface/offset_surface.rs and exact tube offsets in surface/torus.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class SurfaceOfRevolution3d
{
    /// <summary>Creates an offset in the original rational spline chart of this revolution.</summary>
    /// <param name="distance">The signed distance along the U-by-V unit normal.</param>
    /// <param name="swapParameters">Exchanges the spline axes before orienting the offset.</param>
    /// <returns>The offset. Cylinders, cones, spheres, tori, and recognized circular profiles support analytic continuation.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The offset distance is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The original spline chart cannot be represented.</exception>
    public OffsetSurface3d CreateSplineOffset(double distance, bool swapParameters = false)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var spline = ToBSplineSurface();
        if (swapParameters)
            spline = spline.SwapUV();

        var axis = swapParameters ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var angle = StepDomain.U.Length * RadiansPerDegree;
        AnalyticRevolutionExtension.CircularGenerator? generator = _circularProfile
            ? new(Frame.Origin, StepDomain.V.Length * RadiansPerDegree, _firstRadius, _firstRadius != 0)
            : _profile is not null ? AnalyticRevolutionExtension.ReadCircularGenerator(spline, axis) : null;
        var analytic = _profile is null || generator.HasValue ? new AnalyticRevolutionExtension(Frame, axis, angle, generator) : null;
        return new(spline, distance, OffsetBasisExtension.Create(spline, null, analytic));
    }

    /// <summary>Offsets a toroidal chart without changing its parameter rectangle.</summary>
    /// <param name="distance">The finite signed change in tube radius. Positive distances expand the tube.</param>
    /// <param name="minimumRadius">The finite positive minimum remaining tube radius, in model units.</param>
    /// <param name="offset">The offset with the same major radius and STEP and spline parameter rectangles.</param>
    /// <returns>True when the source chart is supported and the changed radius is finite and at least <paramref name="minimumRadius"/>.</returns>
    /// <remarks>A horn or spindle source must retain its outward radial control rows after world placement.
    /// An offset that touches or crosses the axis can have singularities inside its parameter rectangle.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance or minimum radius is invalid.</exception>
    public bool TryOffsetToroidal(double distance, double minimumRadius, [NotNullWhen(true)] out SurfaceOfRevolution3d? offset)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(minimumRadius > 0 && double.IsFinite(minimumRadius)))
            throw new ArgumentOutOfRangeException(nameof(minimumRadius));

        offset = null;
        var radius = _secondRadius + distance;
        if (!_circularProfile || !(_firstRadius > 0 && radius >= minimumRadius && double.IsFinite(radius)))
            return false;
        var nonRing = _firstRadius <= _secondRadius;
        if (nonRing && !HasPositiveToroidalControlRows())
            return false;

        if (radius == _secondRadius)
        {
            offset = this;
            return true;
        }
        var shifted = new SurfaceOfRevolution3d(Frame, StepDomain.V, _firstRadius, radius, circularProfile: true);
        SurfaceOfRevolution3d candidate = _adjusted ? new(shifted, StepDomain) : shifted;
        if (nonRing)
        {
            try
            {
                _ = candidate.ToBSplineSurface();
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                return false;
            }
        }
        offset = candidate;
        return true;
    }

    private bool HasPositiveToroidalControlRows()
    {
        // Native row translation uses the direction of the first orbit control. It matches
        // scaling about the major circle while all source rows point outward from the axis.
        var resolution = CertifiedGeometry.Gamma(64) * Math.Max(_firstRadius, _secondRadius);
        var roundoff = CertifiedGeometry.Gamma(128);
        try
        {
            var meridian = CreateLocalSplineProfile(StepDomain.V);
            foreach (var control in meridian.ControlPoints)
                if (!(control.X > resolution) || !control.IsFinite)
                    return false;

            var local = BSplineSurface.CreateRevolutionSector(meridian, Frame3d.Identity, StepDomain.U);
            var placed = local.Transform(Transform3d.FromFrame(Frame));
            var axis = Frame.ZAxis;
            for (var i = 0; i < local.ControlPoints.Length; i++)
            {
                var intended = local.ControlPoints[i];
                var radius = double.Hypot(intended.X, intended.Y);
                var world = placed.ControlPoints[i];
                if (!MatchesPlacement(world, intended, radius))
                    return false;

                // Native stores homogeneous controls and computes the divisor from the first
                // world control of each orbit after returning to Euclidean coordinates.
                var weight = placed.Weights[i];
                var euclidean = new Point3d(world.X * weight / weight, world.Y * weight / weight, world.Z * weight / weight);
                if (!MatchesPlacement(euclidean, intended, radius))
                    return false;
                if (i < local.ControlPointCountV)
                {
                    var vector = euclidean.OffsetFrom(Frame.Origin);
                    var radial = vector.Subtract(axis.Scale(vector.Dot(axis)));
                    var divisor = Math.Sqrt(radial.LengthSquared);
                    if (!(divisor > resolution && Math.Abs(divisor - radius) <= roundoff * radius))
                        return false;
                }
            }
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return false;
        }

        bool MatchesPlacement(Point3d world, Point3d intended, double radius)
        {
            var actual = Frame.ToLocal(world);
            var error = actual.OffsetFrom(intended);
            return actual.IsFinite && double.Hypot(error.X, error.Y) <= roundoff * radius &&
                Math.Abs(error.Z) <= roundoff * Math.Max(radius, Math.Abs(intended.Z));
        }
    }
}
