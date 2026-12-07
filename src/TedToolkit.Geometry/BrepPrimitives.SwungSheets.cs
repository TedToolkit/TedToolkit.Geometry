// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts create_swung_primitive in primitive/primitive_creation/p3/construct.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds swung sheet faces from every trajectory and profile pair.</summary>
    /// <param name="trajectories">Bounded curves supplying XY coordinates, in the order used for normalization and construction.</param>
    /// <param name="profiles">Bounded curves supplying X radii and Z heights, in the order used for normalization and construction.</param>
    /// <param name="scale">The finite nonzero multiplier for the normalized horizontal coordinates.</param>
    /// <param name="modelTolerance">The positive finite model distance used for the normalizing plane contact and natural face construction.</param>
    /// <param name="cancellationToken">Cancels curve preparation and surface assembly.</param>
    /// <returns>A B-rep of natural faces. Each face retains its periodic seams and can enclose a region when closed.</returns>
    /// <remarks>The first profile's starting Y sets a constant-Y plane. The search for the first trajectory's plane
    /// contact is restricted to the common parameter interval of the first two spline forms. The absolute X at the
    /// first contact normalizes every pair. If there is no contact, the absolute X at the first profile's start is used.
    /// Analytic inputs are converted to their exact bounded spline forms. Faces separated by continuity or pole
    /// partitions retain independent boundary edges.</remarks>
    /// <exception cref="ArgumentException">Either input set is empty or a curve lacks a bounded spline form.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The scale or model tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The horizontal normalization or the geometry cannot be represented.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public static Brep CreateSwungSheets(ReadOnlySpan<ICurve3d> trajectories, ReadOnlySpan<ICurve3d> profiles,
        double scale = 1, double modelTolerance = Brep.DefaultTolerance, CancellationToken cancellationToken = default)
    {
        if (trajectories.IsEmpty)
            throw new ArgumentException("A swung sheet requires a trajectory.", nameof(trajectories));
        if (profiles.IsEmpty)
            throw new ArgumentException("A swung sheet requires a profile.", nameof(profiles));
        if (scale == 0 || !double.IsFinite(scale))
            throw new ArgumentOutOfRangeException(nameof(scale));
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));

        var paths = ReadSplines(trajectories, nameof(trajectories));
        var sections = ReadSplines(profiles, nameof(profiles));
        var sectionStart = profiles[0].Evaluate(profiles[0].DomainStart);
        var pathRange = new ParameterInterval(paths[0].DomainStart, paths[0].DomainEnd);
        var sectionRange = new ParameterInterval(sections[0].DomainStart, sections[0].DomainEnd);
        var contacts = pathRange.TryIntersect(sectionRange, out var search)
            ? paths[0].IntersectPlane(new(sectionStart, new(0, 1, 0)), search, modelTolerance)
            : [];
        var normalizedScale = scale / Math.Abs(contacts.Length == 0 ? sectionStart.X : contacts[0].Point.X);
        if (normalizedScale == 0 || !double.IsFinite(normalizedScale))
            throw new ArithmeticException("The first trajectory and profile cannot normalize the horizontal scale.");

        var boundary = new SolidBoundary(modelTolerance);
        foreach (var path in paths)
            foreach (var section in sections)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var surface = BSplineSurface.CreateSwung(section, path, normalizedScale);
                var (u, v) = ReadNaturalFaceBreaks(surface, SurfaceContinuityLevel.G1);
                var (patches, _) = PartitionNaturalFaces(surface, u, v, modelTolerance, cancellationToken);
                foreach (var patch in patches)
                    AddNaturalSurfacePatches(boundary, patch, [patch], modelTolerance, cancellationToken);
            }
        return boundary.BuildSweep(orientClosedRegions: true);

        BSplineCurve[] ReadSplines(ReadOnlySpan<ICurve3d> curves, string name)
        {
            var result = new BSplineCurve[curves.Length];
            for (var i = 0; i < result.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                result[i] = ReadSweepSpline(curves[i], modelTolerance, name);
            }
            return result;
        }
    }
}
