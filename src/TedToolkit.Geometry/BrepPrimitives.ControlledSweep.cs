// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts controlled sweep skinning and source face mapping in solidcore-ops/src/sweep/controlled.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Identifies the profile curve that produced a wall of a controlled sweep.</summary>
/// <param name="Face">The wall face ID in the output body.</param>
/// <param name="ProfileCurveIndex">The zero-based index in the original input profile.</param>
public readonly record struct ControlledSweepWall(BrepFaceId Face, int ProfileCurveIndex);

/// <summary>A capped sweep and the source of each face in its body.</summary>
/// <param name="Body">The swept solid.</param>
/// <param name="StartCaps">The face IDs at the authored section.</param>
/// <param name="EndCaps">The face IDs at the final section.</param>
/// <param name="Walls">The wall faces and their original profile curve indices.</param>
/// <param name="StationCount">The number of sections skinned through.</param>
public sealed record ControlledSweepResult(Brep Body, ImmutableArray<BrepFaceId> StartCaps, ImmutableArray<BrepFaceId> EndCaps,
    ImmutableArray<ControlledSweepWall> Walls, int StationCount);

public static partial class BrepPrimitives
{
    /// <summary>Interpolates a capped solid through controlled placements of a closed planar profile.</summary>
    /// <param name="profile">The bounded spatial curves forming the closed loops of the authored section.</param>
    /// <param name="profileNormal">The finite nonzero, oriented plane normal of the section.</param>
    /// <param name="path">The measured, open path of tangent line, arc and helix pieces.</param>
    /// <param name="options">The orientation, twist, scale or guide rails.</param>
    /// <param name="modelTolerance">The positive finite model distance for matching section endpoints.</param>
    /// <param name="cancellationToken">Cancels station placement and surface interpolation.</param>
    /// <returns>The capped solid with its wall provenance.</returns>
    /// <remarks>The cubic skin interpolates the stations. Between stations it is an approximation.
    /// Construction applies the SolidCraft limits of four turns of twist, scale from 0.01 to 100,
    /// five degrees of parallel crossing angle and a 0.001 direction sine.
    /// A kink within a profile curve can yield multiple wall faces with the same input index.</remarks>
    /// <exception cref="ArgumentException">The laws, profile or guide intersections are invalid.</exception>
    /// <exception cref="NotSupportedException">The path is closed or has a tangent break.</exception>
    /// <exception cref="InvalidOperationException">The skin and caps do not form a solid.</exception>
    public static ControlledSweepResult CreateControlledSweep(ReadOnlySpan<ICurve3d> profile, Vector3d profileNormal,
        SweepStationPath path, SweepStationOptions? options = null, double modelTolerance = Brep.DefaultTolerance,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(path);
        if (profile.Length is < 1 or > 1000)
            throw new ArgumentOutOfRangeException(nameof(profile));
        if (!(modelTolerance > 0 && double.IsFinite(modelTolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        cancellationToken.ThrowIfCancellationRequested();
        if (!path.CornerFractions.IsEmpty)
            throw new NotSupportedException("A controlled sweep cannot follow a path with corners. Adjacent pieces must meet tangentially.");
        if (path.IsClosed)
            throw new NotSupportedException("A controlled sweep cannot follow a closed path.");

        options ??= new();
        var laws = options with
        {
            MinimumCrossingRadians = Math.Max(Math.PI / 36, options.MinimumCrossingRadians),
            MinimumAcross = Math.Max(.001, options.MinimumAcross),
            MaximumTwistRadians = Math.Min(8 * Math.PI, options.MaximumTwistRadians),
            MinimumEndScale = Math.Max(.01, options.MinimumEndScale),
            MaximumEndScale = Math.Min(100, options.MaximumEndScale),
        };
        var sites = path.GetSkinFractions(laws);
        var requests = sites.Select(SweepStationRequest.At).ToArray();
        var stations = path.GetStations(profileNormal, requests, laws, cancellationToken);
        var sources = ReadSweepProfile(profile, modelTolerance);
        var (section, originalIndices) = OrderControlledProfile(sources, path.StartTangent, modelTolerance);
        var pieces = Array.ConvertAll(section.Edges, edge => edge.Curve);
        var wires = new BSplineCurve[stations.Length][];
        for (var i = 0; i < stations.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var placement = stations[i].GetPlacement(path.Start);
            wires[i] = Array.ConvertAll(pieces, curve => MapProfile(curve, placement.Transform));
        }

        var surfaces = FitSectionSkin(wires, sites.AsSpan(), 3, cancellationToken);
        var boundary = new SolidBoundary();
        var first = AddCurveSweepStation(boundary, section, ReadSections(surfaces, atStart: true), modelTolerance);
        var last = AddCurveSweepStation(boundary, section, ReadSections(surfaces, atStart: false), modelTolerance);
        // The strips were fitted with common sites. Adjacent strips share the same trajectory
        // of their joined profile vertex, so use one spatial edge and two trim occurrences.
        AddCurveSweepBand(boundary, section, surfaces, first, last);
        var startFace = boundary.FaceCount;
        AddCap(first, stations[0].GetPlacement(path.Start), reverse: false);
        var endFace = boundary.FaceCount;
        AddCap(last, stations[^1].GetPlacement(path.Start), reverse: true);
        var body = boundary.BuildSweep().PromotePlanarSkinWalls(startFace, cancellationToken);
        if (!body.IsManifoldSolid)
            throw new InvalidOperationException("The controlled sweep does not form a solid.");
        return new(body, [.. Enumerable.Range(startFace, endFace - startFace).Select(i => new BrepFaceId(i))],
            [.. Enumerable.Range(endFace, body.Faces.Length - endFace).Select(i => new BrepFaceId(i))],
            [.. originalIndices.Select((source, i) => new ControlledSweepWall(new(i), source))], stations.Length);

        void AddCap(CurveSweepStation station, Transform3d placement, bool reverse)
        {
            var frame = section.CapFrame!.Value;
            var x = placement.Transform(frame.XAxis);
            var y = placement.Transform(frame.YAxis);
            if (!Frame3d.TryCreateFromStep(placement.Transform(frame.Origin), x.Cross(y), x, out var chart) ||
                Array.Exists(station.Edges, edge => edge is null))
                throw new InvalidOperationException("The sweep end section cannot support a planar cap.");
            var edges = new ProfileEdge[section.Edges.Length];
            for (var i = 0; i < edges.Length; i++)
                edges[i] = section.Edges[i] with { Curve = station.Sections[i] };
            AddProfileCaps(boundary, section with { Edges = edges, CapFrame = chart }, chart,
                Array.ConvertAll(station.Edges, edge => edge!.Value), reverse, analytic: true);
        }
    }

    private static (SweepProfile Profile, int[] Sources) OrderControlledProfile(BSplineCurve[] profile,
        Vector3d startDirection, double tolerance)
    {
        var pieces = new List<BSplineCurve>();
        var sources = new List<int>();
        for (var i = 0; i < profile.Length; i++)
        {
            foreach (var part in SplitSweepCurves([profile[i]], tolerance))
            {
                pieces.Add(part);
                sources.Add(i);
            }
        }
        var order = new List<int>(pieces.Count);
        var prepared = BuildSweepProfile([.. pieces], tolerance, _ => startDirection, curveOrder: order);
        if (prepared.CapFrame is null)
            throw new ArgumentException("The controlled sweep profile must form closed planar regions.", nameof(profile));
        return (prepared, order.Select(i => sources[i]).ToArray());
    }
}
