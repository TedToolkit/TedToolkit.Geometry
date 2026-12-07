// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cornered_sweep in sweep/cornered.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Sweeps a closed planar section through a chain of lines and circular arcs with mitered corners.</summary>
    /// <param name="profile">The bounded curves of the closed section, modeled at the beginning of the path.</param>
    /// <param name="profileNormal">The oriented plane normal of the section.</param>
    /// <param name="path">The measured path, in sweep order. Circular arcs must have tangent joins.</param>
    /// <param name="options">The section placement and scale. Linear end scaling requires an open path of lines.</param>
    /// <param name="modelTolerance">The finite positive distance for matching section boundaries.</param>
    /// <param name="cancellationToken">Cancels section placement and wall construction.</param>
    /// <returns>A closed oriented solid. An open path has planar end caps.</returns>
    /// <remarks>The two walls next to a line corner share the same affine section on its bisecting plane.</remarks>
    /// <exception cref="ArgumentException">The path, profile, or placement law is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The model tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The sweep asks for twist, rails, a helix, an arc with scaling or a corner,
    /// or a closed path with scaling or a corner at its closing joint.</exception>
    /// <exception cref="InvalidOperationException">The walls and caps cannot be sewn into a manifold solid.</exception>
    public static Brep CreateCorneredSweep(ReadOnlySpan<ICurve3d> profile, Vector3d profileNormal, SweepStationPath path,
        SweepStationOptions? options = null, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(path);
        if (profile.IsEmpty)
            throw new ArgumentException("Supply at least one section curve.", nameof(profile));
        if (!(modelTolerance > 0 && double.IsFinite(1000 * modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        options ??= new();
        if (options.TwistRadians != 0 || !options.Rails.IsDefaultOrEmpty)
            throw new NotSupportedException("A cornered sweep does not support twist or guide rails.");

        var scaled = options.EndScale != 1;
        var closed = path.IsClosed;
        if (closed && scaled)
            throw new NotSupportedException("A closed cornered sweep cannot change scale.");
        if (closed && !path.HasTangentClosure)
            throw new NotSupportedException("The closing joint of a cornered sweep must be tangent.");

        var requests = new SweepStationRequest[path.JointFractions.Length + 2];
        requests[0] = SweepStationRequest.At(0);
        requests[^1] = SweepStationRequest.At(1);
        var nextCorner = 0;
        for (var i = 0; i < path.JointFractions.Length; i++)
        {
            var fraction = path.JointFractions[i];
            requests[i + 1] = nextCorner < path.CornerFractions.Length && path.CornerFractions[nextCorner] == fraction
                ? SweepStationRequest.AtCorner(nextCorner++) : SweepStationRequest.At(fraction);
        }

        var rotations = new SweepPathRotation?[requests.Length - 1];
        for (var i = 0; i < rotations.Length; i++)
        {
            var (rotation, rise) = path.ReadSweepPiece(i);
            if (rise != 0)
                throw new NotSupportedException("A cornered sweep cannot follow a helix.");
            if (rotation.HasValue && (scaled || requests[i].CornerIndex.HasValue || requests[i + 1].CornerIndex.HasValue))
                throw new NotSupportedException("A circular sweep piece requires tangent joins and constant scale.");
            rotations[i] = rotation;
        }

        var stations = path.GetStations(profileNormal, requests, options, cancellationToken);
        var section = OrderControlledProfile(ReadSweepProfile(profile, modelTolerance), path.StartTangent, modelTolerance).Profile;
        var curves = Array.ConvertAll(section.Edges, edge => edge.Curve);
        var sections = new BSplineCurve[stations.Length][];
        for (var i = 0; i < sections.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (closed && i == sections.Length - 1)
                sections[i] = sections[0];
            else
            {
                var motion = stations[i].GetPlacement(path.Start);
                sections[i] = motion == Transform3d.Identity ? curves : Array.ConvertAll(curves, curve => MapProfile(curve, motion.Transform));
            }
        }

        var parts = new List<Brep>();
        for (var i = 0; i < rotations.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (rotations[i] is { } arc)
            {
                var degrees = double.RadiansToDegrees(arc.AngleRadians);
                parts.Add(CreateRotationalSweep(sections[i], arc.Center, arc.Axis, degrees, tolerance: modelTolerance));
                continue;
            }
            var band = new BSplineSurface[curves.Length];
            for (var j = 0; j < band.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                band[j] = BSplineSurface.CreateRuledBand(sections[i][j], sections[i + 1][j]);
            }
            var boundary = new SolidBoundary(modelTolerance);
            var start = AddCurveSweepStation(boundary, section, sections[i], modelTolerance);
            var end = AddCurveSweepStation(boundary, section, sections[i + 1], modelTolerance);
            AddCurveSweepBand(boundary, section, band, start, end);
            parts.Add(boundary.BuildSweep().PromotePlanarSkinWalls(band.Length, cancellationToken));
        }

        if (!closed)
        {
            parts.Add(CreatePlanarFaces(sections[0], modelTolerance, cancellationToken));
            parts.Add(CreatePlanarFaces(sections[^1], modelTolerance, cancellationToken));
        }
        cancellationToken.ThrowIfCancellationRequested();
        var sewn = BrepStitcher.StitchAdvanced(parts.ToArray(), modelTolerance, new(SplitEdgesAtVertices: false));
        var solid = BrepStitcher.OrientTrimmedSurfaces(sewn.Body, modelTolerance: modelTolerance).Body;
        if (!solid.IsManifoldSolid)
            throw new InvalidOperationException("The cornered sweep did not sew into a manifold solid.");
        return solid.WithCertifiedSweepSupports();
    }
}
