// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/offset.rs::draft and the replacement-support paths in topology/brep/local_operation.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Drafts selected solid faces and rebuilds the closed boundary where the supports meet.</summary>
    /// <param name="faces">Distinct face IDs from this snapshot.</param>
    /// <param name="draft">The neutral plane, pull direction, and signed angle.</param>
    /// <param name="tolerance">A positive modeling tolerance, or the body tolerance when omitted.</param>
    /// <param name="cancellationToken">Cancels support preparation or boundary construction.</param>
    /// <returns>The new outward solid.</returns>
    /// <remarks>Supports convex planar cells, circular walls between coaxial planar caps, and coaxial bores ending on spherical faces.
    /// A planar flat on a capped cylinder can be drafted about its neutral cap when the drafted plane crosses the cylinder rim.
    /// A circular outer wall can also lean past an off-axis blind bore when the new cone crosses the bore at both end planes.
    /// A positive angle leans the selected faces inward along the pull. The result uses the original cap planes in the coaxial case.</remarks>
    /// <exception cref="ArgumentNullException">The draft is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle, neutral origin, tolerance or face index is outside its supported range.</exception>
    /// <exception cref="ArgumentException">The selection is empty or repeated, the pull lies in the neutral plane, or the source is not a valid outward solid.</exception>
    /// <exception cref="NotSupportedException">A selected support or boundary configuration cannot be drafted.</exception>
    /// <exception cref="InvalidOperationException">The new supports cross, leave no visible change, or fail to enclose a solid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep DraftFaces(ReadOnlySpan<BrepFaceId> faces, SurfaceDraft draft, double? tolerance = null,
        CancellationToken cancellationToken = default) =>
        DraftFacesCore(faces, draft, tolerance, requireLineage: false, cancellationToken).Body;

    internal (Brep Body, int[][] Faces, int[][] Edges) DraftFacesWithLineage(ReadOnlySpan<BrepFaceId> faces, SurfaceDraft draft,
        double? tolerance, CancellationToken cancellationToken)
    {
        var result = DraftFacesCore(faces, draft, tolerance, requireLineage: true, cancellationToken);
        return (result.Body, result.Faces!, result.Edges!);
    }

    private (Brep Body, int[][]? Faces, int[][]? Edges) DraftFacesCore(ReadOnlySpan<BrepFaceId> faces, SurfaceDraft draft,
        double? tolerance, bool requireLineage, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(draft);
        if (!(Math.Abs(draft.AngleRadians) is > 0 and < 1.5697963267948966) || draft.NeutralPlane.Origin.MaximumMagnitude > 1e9)
            throw new ArgumentOutOfRangeException(nameof(draft), "A solid draft requires a supported nonzero angle and neutral origin.");
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (faces.IsEmpty)
            throw new ArgumentException("Select at least one face.", nameof(faces));
        var selected = new HashSet<BrepFaceId>();
        foreach (var face in faces)
        {
            if ((uint)face.Index >= (uint)_faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));
            if (!selected.Add(face))
                throw new ArgumentException("A face may only be selected once.", nameof(faces));
        }
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid || GetMaterialCensus() != (1, 0) || !HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new ArgumentException("Drafting faces requires one valid outward solid.");

        var replacements = new Dictionary<BrepFaceId, DraftedFaceSurface>(faces.Length);
        foreach (var id in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryDraftSurface(id, draft, out var surface, out var refusal))
            {
                if (refusal == DraftSurfaceRefusal.PullInNeutralPlane)
                    throw new ArgumentException("The pull lies in the neutral plane.", nameof(draft));
                throw new NotSupportedException($"Face {id.Index} cannot be drafted ({refusal}).");
            }
            replacements.Add(id, surface);
        }

        var rim = TryDraftCylinderRim(replacements, reach, cancellationToken);
        if (rim is null && requireLineage)
            throw new NotSupportedException("Draft history requires a supported cylinder rim transition.");
        var moved = rim?.Body ?? (ReadAxialBody(this, null, reach, cancellationToken, allowCapRoundoff: true) is { } axial
            ? DraftAxialWalls(axial, replacements, reach, cancellationToken)
            : TryDraftSphericalBore(replacements, reach, cancellationToken) ??
              TryDraftOffAxisBlindBore(replacements, reach, cancellationToken) ??
              DraftPlanarCell(replacements, reach, cancellationToken));
        if (moved.GetMaterialCensus() != (1, 0) || !moved.HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            throw new InvalidOperationException("The drafted supports do not enclose one outward solid.");
        return (moved, rim?.Faces, rim?.Edges);
    }

    private Brep DraftPlanarCell(IReadOnlyDictionary<BrepFaceId, DraftedFaceSurface> drafts, double tolerance,
        CancellationToken cancellationToken)
    {
        var (origin, resolution) = ReadPlanarCellFrame(0, tolerance);
        var supports = ReadPlanarFaceSupports(new bool[_faces.Length], origin, resolution, cancellationToken);
        if (!IsConvexCell(supports, origin, resolution, cancellationToken))
            throw new NotSupportedException("The drafted planar boundary requires one convex cell.");
        var changed = new HashSet<int>();
        foreach (var (face, draft) in drafts)
        {
            if (draft.Support is not PlanarSurface3d plane)
                throw new NotSupportedException("Each drafted support in a planar cell must be planar.");
            var normal = draft.UsesOutwardNormal ? plane.Normal : plane.Normal.Scale(-1);
            var support = new PlanarCellSupport(normal, plane.Origin.OffsetFrom(origin).Dot(normal), false);
            if (!supports[face.Index].IsCoincidentWith(support, resolution))
                changed.Add(face.Index);
            supports[face.Index] = support;
        }

        var groups = new int[supports.Length];
        var grouped = GroupCoincidentSupports(supports, resolution, groups)!;
        var charts = new PlanarSurface3d?[grouped.Length];
        for (var i = 0; i < groups.Length; i++)
            charts[groups[i]] ??= drafts.TryGetValue(new(i), out var draft) ? (PlanarSurface3d)draft.Support : ReadJoinPlane(_faces[i]);
        var emitted = new List<int>();
        var result = BrepPrimitives.BuildPlanarCell(grouped, origin, 0, tolerance, resolution, cancellationToken, emitted, charts);
        if (!changed.Any(index => emitted.Contains(groups[index])))
            throw new InvalidOperationException("No drafted face remains on its new support.");
        if (Array.Exists(_faces, face => face.MassAttribute.HasValue))
            CopyPlanarCellFaceAttributes(result, groups, grouped.Length, emitted);
        return result;
    }

    private static Brep DraftAxialWalls(AxialBody source, IReadOnlyDictionary<BrepFaceId, DraftedFaceSurface> drafts,
        double tolerance, CancellationToken cancellationToken)
    {
        if (drafts.Keys.Any(id => !source.Walls.Any(wall => wall.Face == id)))
            throw new NotSupportedException("An axial draft must select the lateral walls.");

        bool changed = false;
        double[] innerLimit = [double.PositiveInfinity, double.PositiveInfinity];
        foreach (var wall in source.Walls)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var lower = Radius(wall, source.Interval.Min);
            var upper = Radius(wall, source.Interval.Max);
            if (!(lower > tolerance && upper > tolerance && innerLimit[0] - lower > tolerance && innerLimit[1] - upper > tolerance))
                throw new InvalidOperationException("The drafted conic walls collapse or cross at a cap.");
            innerLimit[0] = lower;
            innerLimit[1] = upper;
        }
        if (!changed)
            throw new InvalidOperationException("The draft leaves the wall supports unchanged within the modeling tolerance.");
        return RebuildAxialBands(source, source.Interval, cancellationToken, drafts).WithTolerance(tolerance);

        double Radius(AxialBand wall, double station)
        {
            var center = source.Axis.Origin.Along(source.Axis.ZAxis, station);
            var old = wall.Section(source.Interval, station);
            var before = old.Evaluate(old.DomainStart).OffsetFrom(center).Length;
            if (!drafts.TryGetValue(wall.Face, out var draft))
                return before;
            var after = draft.Support switch
            {
                CylinderSurface3d cylinder => cylinder.Radius,
                ConeSurface3d cone => Math.FusedMultiplyAdd(center.OffsetFrom(cone.Frame.Origin).Dot(cone.Frame.ZAxis), cone.Slope,
                    cone.RadiusAtOrigin),
                _ => throw new NotSupportedException("A drafted axial wall requires a circular support."),
            };
            changed |= Math.Abs(after - before) > tolerance;
            return after;
        }
    }
}
