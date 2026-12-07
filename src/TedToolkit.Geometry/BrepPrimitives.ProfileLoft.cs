// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts sweep/api_surfaces.rs and primitive/primitive_creation/p2/skin.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>How an affine-station sweep treats its terminal sections.</summary>
public enum StationSweepEnds
{
    /// <summary>Builds the interpolated walls without introducing end faces.</summary>
    Open,

    /// <summary>Closes the walls with planar caps at both ends.</summary>
    Capped,

    /// <summary>Sews the coincident terminal boundaries of the walls to each other.</summary>
    Joined,
}

/// <summary>An uncapped loft and the original section curves that contributed to its faces.</summary>
/// <param name="Body">The loft with its sewn face and edge topology.</param>
/// <param name="FaceSources">For each output face, sorted indices into the input curves in section order.</param>
public sealed record LoftSheetResult(Brep Body, ImmutableArray<ImmutableArray<int>> FaceSources);

public static partial class BrepPrimitives
{
    private const int MaxLoftCurves = 16_384;

    /// <summary>Interpolates walls through ordered cross-sections and optionally adds planar caps.</summary>
    /// <param name="sections">The bounded curves of each section. Closed planar sections may have corresponding holes.</param>
    /// <param name="degree">The degree along the loft, from one through three, limited by the number of sections.</param>
    /// <param name="capEnds">Whether to require a solid closed by planar caps.</param>
    /// <param name="modelTolerance">The positive model distance for joining curves and sewing faces.</param>
    /// <param name="cancellationToken">Cancels preparation, interpolation, and topology construction.</param>
    /// <returns>The interpolated sheet or capped solid.</returns>
    /// <exception cref="ArgumentException">The sections, degree, or tolerance are invalid.</exception>
    /// <exception cref="ArithmeticException">An interpolated spline exceeds the available precision.</exception>
    /// <exception cref="InvalidOperationException">The topology cannot be sewn or capped as requested.</exception>
    public static Brep CreateLoft(ReadOnlySpan<ImmutableArray<ICurve3d>> sections, int degree = 3, bool capEnds = true,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default) =>
        CreateProfileLoft(ReadLoftProfiles(sections, equalCounts: false, modelTolerance, cancellationToken), degree,
            capEnds ? StationSweepEnds.Capped : StationSweepEnds.Open, modelTolerance, cancellationToken).Body;

    /// <summary>Interpolates an uncapped skin and traces each face to the curves that produced it.</summary>
    /// <param name="sections">Two or more sections with equal input curve counts. Each curve uses a unit parameter span.</param>
    /// <param name="degree">The degree along the loft, from one through three, limited by the number of sections.</param>
    /// <param name="modelTolerance">The positive model distance for joining curves and sewing faces.</param>
    /// <param name="cancellationToken">Cancels preparation, interpolation, and topology construction.</param>
    /// <returns>The skin and its face sources in body face order.</returns>
    /// <inheritdoc cref="CreateLoft" path="/exception"/>
    public static LoftSheetResult CreateLoftSheet(ReadOnlySpan<ImmutableArray<ICurve3d>> sections, int degree = 3,
        double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default) =>
        CreateProfileLoft(ReadLoftProfiles(sections, equalCounts: true, modelTolerance, cancellationToken), degree,
            StationSweepEnds.Open, modelTolerance, cancellationToken, trace: true);

    /// <summary>Sweeps a profile through explicitly supplied affine station maps.</summary>
    /// <param name="profile">The bounded section curves in their authored coordinates.</param>
    /// <param name="stations">Two through 4096 regular affine maps in sweep order.</param>
    /// <param name="ends">The requested terminal treatment.</param>
    /// <param name="modelTolerance">The positive model distance for joining curves and sewing faces.</param>
    /// <param name="cancellationToken">Cancels map application, interpolation, and topology construction.</param>
    /// <returns>The interpolated body with the requested end treatment.</returns>
    /// <remarks>The station maps transform spline controls exactly. The loft degree is at most three.</remarks>
    /// <exception cref="ArgumentException">A profile, station map, end treatment, or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">Capping or joining the walls failed to produce a solid.</exception>
    public static Brep CreateStationSweep(ReadOnlySpan<ICurve3d> profile, ReadOnlySpan<Transform3d> stations,
        StationSweepEnds ends = StationSweepEnds.Capped, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        ValidateProfileLoftTolerance(modelTolerance);
        if (stations.Length is < 2 or > 4096)
            throw new ArgumentOutOfRangeException(nameof(stations));
        if (profile.Length is < 1 or > MaxLoftCurves || (long)profile.Length * stations.Length > 400_000)
            throw new ArgumentOutOfRangeException(nameof(profile));
        if (ends is not (StationSweepEnds.Open or StationSweepEnds.Capped or StationSweepEnds.Joined))
            throw new ArgumentOutOfRangeException(nameof(ends));
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var map in stations)
            if (map.CheckAffineRegularity() != ToleranceVerdict.Yes || map.Origin.MaximumMagnitude > 1e9 ||
                map.XAxis.Length >= 1e6 || map.YAxis.Length >= 1e6 || map.ZAxis.Length >= 1e6)
                throw new ArgumentException("Each station must be a bounded, proved regular affine map.", nameof(stations));

        var originals = ReadSweepProfile(profile, modelTolerance);
        var sections = new BSplineCurve[stations.Length][];
        for (var i = 0; i < stations.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var map = stations[i];
            sections[i] = Array.ConvertAll(originals, curve => MapProfile(curve, map.Transform));
        }
        return CreateProfileLoft(sections, Math.Min(3, sections.Length - 1), ends, modelTolerance, cancellationToken).Body;
    }

    private static BSplineCurve[][] ReadLoftProfiles(ReadOnlySpan<ImmutableArray<ICurve3d>> sections, bool equalCounts,
        double tolerance, CancellationToken cancellationToken)
    {
        ValidateProfileLoftTolerance(tolerance);
        if (sections.Length is < 2 or > MaxLoftCurves)
            throw new ArgumentOutOfRangeException(nameof(sections));
        var totalCount = 0;
        foreach (var section in sections)
        {
            if (section.IsDefaultOrEmpty || section.Length > MaxLoftCurves - totalCount ||
                equalCounts && section.Length != sections[0].Length)
                throw new ArgumentException("The loft section curve counts are invalid or exceed the supported total.", nameof(sections));
            totalCount += section.Length;
        }
        var profiles = new BSplineCurve[sections.Length][];
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var section = sections[i];
            var curves = new BSplineCurve[section.Length];
            for (var j = 0; j < curves.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var curve = ReadSweepSpline(section[j], tolerance, nameof(sections));
                // Traced sheets normalize authored NURBS and straight segments before concatenation.
                curves[j] = equalCounts && section[j] is not (Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d)
                    ? curve.Reparameterize(new(0, 1)) : curve;
            }
            profiles[i] = curves;
        }
        return profiles;
    }

    private static void ValidateProfileLoftTolerance(double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(1000 * tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }
}
