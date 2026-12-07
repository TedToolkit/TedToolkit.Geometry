// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the multi-profile SmBSplineSurface::CreateSweepSurface overload in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Selects the blending function between adjacent profiles of a sweep.</summary>
public enum SweepProfileBlend
{
    /// <summary>Blends linearly.</summary>
    Linear,
    /// <summary>Uses a cubic with zero first derivative at both ends.</summary>
    Cubic,
    /// <summary>Uses a quintic with zero first and second derivatives at both ends.</summary>
    Quintic,
    /// <summary>Uses a seventh-degree polynomial with its first three derivatives zero at both ends.</summary>
    Septic,
}

/// <summary>Controls how a curve network is prepared and blended for a multi-profile sweep.</summary>
/// <param name="Tolerance">The positive model-space tolerance for polynomial approximation and closure. Null or zero uses the network scale.</param>
/// <param name="IntermediateRailControls">The number of candidate rail knots inserted between profiles on a sparse rail net.</param>
/// <param name="Blend">The blending function for successive profile controls.</param>
public sealed record ProfileSweepOptions(double? Tolerance = null, int IntermediateRailControls = 4,
    SweepProfileBlend Blend = SweepProfileBlend.Quintic);

public sealed partial class BSplineSurface
{
    /// <summary>Builds a local-frame sweep from intersecting ordered profiles and rails.</summary>
    /// <param name="profiles">At least two continuous cross sections, in the order they meet each rail.</param>
    /// <param name="rails">At least two continuous guides, in the order they meet each profile.</param>
    /// <param name="options">The network tolerance, intermediate knots, and blend function.</param>
    /// <returns>A polynomial patch on the unit square, with U following the rails and V following the profiles.</returns>
    /// <remarks>
    /// Each rail must intersect each profile. Crossing parameters are aligned within each family.
    /// Rational input curves are approximated with polynomial curves in the original parameterization.
    /// The pair-intersection search uses one hundred times the approximation tolerance, following SMLib.
    /// At each rail control's Greville parameter, the sweep blends normalized profile controls in frames
    /// built from the adjacent rails. This control-net construction can deviate from the prepared network away from its crossings.
    /// </remarks>
    /// <exception cref="ArgumentException">The network, options, crossing order, or sweep frames are invalid.</exception>
    /// <exception cref="ArithmeticException">An aligned curve or swept control net cannot be represented.</exception>
    public static BSplineSurface CreateProfileSweep(ReadOnlySpan<BSplineCurve> profiles, ReadOnlySpan<BSplineCurve> rails,
        ProfileSweepOptions? options = null)
    {
        options ??= new();
        ValidateSurfaceNetworkFamily(profiles, nameof(profiles));
        ValidateSurfaceNetworkFamily(rails, nameof(rails));
        if ((long)rails.Length * profiles.Length > Array.MaxLength)
            throw new ArgumentException("The sweep network has too many crossings.");
        if (options.Tolerance is double value && !(value >= 0 && double.IsFinite(value)) ||
            options.IntermediateRailControls < 0 || !Enum.IsDefined(options.Blend))
            throw new ArgumentOutOfRangeException(nameof(options));
        var tolerance = options.Tolerance is > 0 ? options.Tolerance.Value : DefaultSurfaceNetworkTolerance(rails, profiles);
        var (preparedRails, preparedProfiles, railSites, profileSites) = PreparePolynomialSurfaceNetwork(
            rails, profiles, tolerance, tolerance * 100, options.IntermediateRailControls);
        return BlendSweepProfiles(preparedRails, preparedProfiles, railSites, profileSites, options.Blend);
    }

    private static BSplineSurface BlendSweepProfiles(BSplineCurve[] rails, BSplineCurve[] profiles,
        double[] railSites, double[] profileSites, SweepProfileBlend blend)
    {
        var railBasis = rails[0];
        var profileBasis = profiles[0];
        var railSitesPerControl = GetGrevilleSites(railBasis);
        var profileSitesPerControl = GetGrevilleSites(profileBasis);
        var u = railSitesPerControl.Length;
        var v = profileSitesPerControl.Length;
        if ((long)u * v > Array.MaxLength)
            throw new ArgumentException("The profile sweep control grid exceeds the supported array size.");

        var railBands = GetSweepControlBands(railSites, railSitesPerControl);
        var profileBands = GetSweepControlBands(profileSites, profileSitesPerControl);
        var points = new Point3d[u * v];
        var localLower = new Point3d[v];
        var localUpper = new Point3d[v];
        for (var i = 1; i < railSites.Length; i++)
        {
            var start = railSites[i - 1];
            var end = railSites[i];
            if (end - start < 1e-12)
                throw new ArgumentException("Adjacent profiles must have separated sweep sites.", nameof(profiles));
            var lower = profiles[i - 1].ControlPoints;
            var upper = profiles[i].ControlPoints;
            for (var j = 1; j < profileSites.Length; j++)
            {
                var first = rails[j - 1];
                var second = rails[j];
                var from = CreateProfileSweepFrame(first, second, start);
                var to = CreateProfileSweepFrame(first, second, end);
                var firstColumn = profileBands[j - 1];
                var endColumn = profileBands[j];
                for (var column = firstColumn; column < endColumn; column++)
                {
                    localLower[column] = from.ToNormalized(lower[column]);
                    localUpper[column] = to.ToNormalized(upper[column]);
                }
                for (var row = railBands[i - 1]; row < railBands[i]; row++)
                {
                    var site = railSitesPerControl[row];
                    var at = CreateProfileSweepFrame(first, second, site);
                    var fraction = SweepProfileFraction((site - start) / (end - start), blend);
                    for (var column = firstColumn; column < endColumn; column++)
                    {
                        var a = localLower[column];
                        var b = localUpper[column];
                        var point = at.ToWorld(new(double.Lerp(a.X, b.X, fraction),
                            double.Lerp(a.Y, b.Y, fraction), double.Lerp(a.Z, b.Z, fraction)));
                        if (!point.IsFinite)
                            throw new ArithmeticException("A profile sweep control exceeds the finite coordinate range.");
                        points[row * v + column] = point;
                    }
                }
            }
        }
        return new(railBasis.Degree, profileBasis.Degree, points, railBasis.Knots, profileBasis.Knots);
    }

    private static double[] GetGrevilleSites(BSplineCurve curve)
    {
        var sites = new double[curve.ControlPoints.Length];
        for (var i = 0; i < sites.Length; i++)
            sites[i] = SplineKnots.Average(curve.Knots.Slice(i + 1, curve.Degree));
        return sites;
    }

    private static int[] GetSweepControlBands(double[] crossings, double[] greville)
    {
        // The first Greville site at or above a crossing belongs to the interval ending there.
        var bands = new int[crossings.Length];
        var last = 0;
        for (var i = 1; i < crossings.Length; i++)
        {
            while (last < greville.Length - 1 && greville[last] < crossings[i])
                last++;
            bands[i] = last + 1;
        }
        bands[^1] = greville.Length;
        return bands;
    }

    private static double SweepProfileFraction(double t, SweepProfileBlend blend) => blend switch
    {
        SweepProfileBlend.Linear => t,
        SweepProfileBlend.Cubic => t * t * (3 - 2 * t),
        SweepProfileBlend.Quintic => t * t * t * (t * (6 * t - 15) + 10),
        SweepProfileBlend.Septic => t * t * t * t * (t * (t * (70 - 20 * t) - 84) + 35),
        _ => throw new ArgumentOutOfRangeException(nameof(blend)),
    };

    private static ProfileSweepFrame CreateProfileSweepFrame(BSplineCurve first, BSplineCurve second, double site)
    {
        var (a, firstTangent) = first.EvaluateWithDerivative(site, SplineKnotSide.Left);
        var (b, secondTangent) = second.EvaluateWithDerivative(site, SplineKnotSide.Left);
        var x = b.OffsetFrom(a);
        var scale = x.Length;
        if (!(scale > 0 && double.IsFinite(scale)) || !firstTangent.TryUnitize(out var u) ||
            !secondTangent.TryUnitize(out var v) || !Frame3d.TryCreate(a, x.Divide(scale), u.Add(v).Scale(.5), out var frame))
            throw new ArgumentException("Adjacent rails must define a regular local sweep frame.", nameof(second));
        return new(frame, scale);
    }

    private readonly record struct ProfileSweepFrame(Frame3d Frame, double Width)
    {
        public Point3d ToNormalized(Point3d point)
        {
            var local = Frame.ToLocal(point);
            return new(local.X / Width, local.Y, local.Z);
        }

        public Point3d ToWorld(Point3d point) => Frame.ToWorld(new Point3d(point.X * Width, point.Y, point.Z));
    }
}
