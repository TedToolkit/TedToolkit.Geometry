// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the merged uniform offset in offset/offset_executive/p2.rs::offset_brep_simple.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Moves the entire solid boundary by the same normal distance and joins the displaced faces.</summary>
    /// <param name="distance">The finite displacement in model units, with magnitude at most 1e6. Positive expands the solid.
    /// A nonzero displacement must have a magnitude at least the source body's tolerance.</param>
    /// <param name="tolerance">The positive modeling tolerance, or the body's positive tolerance when omitted.</param>
    /// <param name="cancellationToken">Cancels validation or boundary construction.</param>
    /// <returns>A closed body containing the displaced material, or an empty body when a supported inset consumes the boundary.
    /// Zero returns the validated source snapshot.</returns>
    /// <remarks>Supports convex polygonal solids, spheres, closed single-face ring tori, capped circular cylinders and frusta,
    /// rectangular solids with independent straight rounds, and convex planar bases with separate conic bosses.
    /// Inward offsets also support convex planar bases with separate convex planar bosses and polygonal prisms
    /// with circular through holes, including holes that cross displaced side walls.
    /// Inward offsets of supported nonconvex polygonal prisms can return one solid or several separated solid components.
    /// A ring torus partitioned into faces on one support can retain its original trims and topology.
    /// Sewing surviving planar bosses uses a modeling tolerance from 10⁻⁹ through 1.
    /// A straight round grows with the displacement and collapses to a sharp edge at the tolerance.
    /// A concave circular root round on a cylindrical boss shrinks during an outward offset. Its collapse is refused.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The boundary is invalid or not outward.</exception>
    /// <exception cref="NotSupportedException">The material or surface configuration has no supported construction.</exception>
    /// <exception cref="BrepOffsetWallsTouchException">Displaced walls touch at a zero-thickness boundary.</exception>
    /// <exception cref="InvalidOperationException">The displaced boundaries fail to enclose a solid.</exception>
    /// <exception cref="ArithmeticException">The offset cannot be represented at the available coordinate precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep OffsetSolid(double distance, double? tolerance = null, CancellationToken cancellationToken = default) =>
        OffsetSolidCore(distance, tolerance, requireSourceResolution: true, cancellationToken);

    internal Brep OffsetSolidCore(double distance, double? tolerance, bool requireSourceResolution,
        CancellationToken cancellationToken)
    {
        if (!(Math.Abs(distance) <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        RoundOffsetSupports.Validate(distance, reach);
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid || GetMaterialCensus() != (1, 0))
            throw new NotSupportedException("The offset requires one solid with a single exterior boundary.");
        var partition = ReadPartitionedRingTorus(cancellationToken);
        if (!(partition is null ? HasValidShellOrientation(allowCurvedProof: true, cancellationToken)
                : HasValidPartitionedRingTorusOrientation(cancellationToken)))
            throw new ArgumentException("The offset requires a valid outward solid.");
        if (distance == 0)
            return this;
        if (requireSourceResolution && Math.Abs(distance) < Tolerance)
            throw new ArgumentOutOfRangeException(nameof(distance), distance,
                FormattableString.Invariant($"The offset magnitude must be at least the source body tolerance ({Tolerance:R})."));

        Brep moved;
        var expectedSolidCount = 1;
        if (ReadShellSphere() is { } sphere)
        {
            var radius = sphere.Radius + distance;
            // FaceuseOffset uses one tenth of the requested approximation tolerance for the collapse test.
            if (distance < 0 && radius <= reach / 10)
                return CreateEmptyBody(reach);
            if (!(radius > reach))
                throw new InvalidOperationException("The resulting spherical radius is within the offset tolerance.");
            if (!double.IsFinite(radius) || radius == sphere.Radius)
                throw new ArithmeticException("The spherical offset exceeds the available coordinate precision.");
            moved = ScaleSphericalOffset(this, sphere.Frame.Origin, radius / sphere.Radius).WithTolerance(reach);
        }
        else if (ReadClosedRingTorus(reach) is { } torus)
        {
            var radius = torus.Support.MinorRadius + distance;
            if (distance < 0 && radius <= reach / 10)
                return CreateEmptyBody(reach);
            moved = MoveClosedRingTorus(torus, radius, reach);
        }
        else if (partition is not null)
        {
            var radius = partition.MinorRadius + distance;
            if (distance < 0 && radius <= reach / 10)
                return CreateEmptyBody(reach);
            moved = MovePartitionedRingTorus(partition, radius, reach, cancellationToken);
        }
        else if (ReadCappedConic(reach, cancellationToken) is { } conic)
        {
            if (distance < 0 && conic.BottomRadius == conic.TopRadius && conic.BottomRadius + distance < reach)
                throw new InvalidOperationException("The inward offset collapses the cylindrical wall.");
            moved = BuildConicOffsetCell(conic, new bool[_faces.Length], distance, reach).Transform(Transform3d.FromFrame(conic.Axis));
            var sources = new[] { conic.Wall, conic.Bottom, conic.Top };
            for (var i = 0; i < sources.Length; i++)
                moved._faces[i] = moved._faces[i].WithMassAttribute(GetFace(sources[i]).MassAttribute);
        }
        else
        {
            moved = (distance < 0 ? TryInsetPlanarFootprintBranches(-distance, reach, cancellationToken) : null)
                ?? TryOffsetCircularBosses(distance, reach, cancellationToken)
                ?? (distance < 0 && ReadHoledOffsetPrism(cancellationToken) is { } prismatic
                    ? BuildHoledPrismInset(prismatic, -distance, false, false, reach, cancellationToken) : null)
                ?? MoveWithPlanarRounds([], distance, reach, cancellationToken, lineage: null, uniform: true)
                ?? OffsetPlanarBoundary(distance, reach, allowNonconvexPrism: true, cancellationToken, out expectedSolidCount);
        }
        if (moved.HasNoTopology())
            return moved;
        if (moved.GetMaterialCensus() != (expectedSolidCount, 0) ||
            !(partition is null ? moved.HasValidShellOrientation(allowCurvedProof: true, cancellationToken)
                : moved.HasValidPartitionedRingTorusOrientation(cancellationToken)))
            throw new InvalidOperationException(expectedSolidCount == 1 ? "The displaced faces do not enclose one outward solid." :
                "The displaced faces do not enclose the expected separated solids.");
        return moved;
    }

    private Brep OffsetConvexPlanes(double distance, double tolerance, CancellationToken cancellationToken) =>
        OffsetPlanarBoundary(distance, tolerance, allowNonconvexPrism: false, cancellationToken, out _);

    private Brep OffsetPlanarBoundary(double distance, double tolerance, bool allowNonconvexPrism, CancellationToken cancellationToken,
        out int expectedSolidCount)
    {
        expectedSolidCount = 1;
        var (origin, resolution) = ReadPlanarCellFrame(distance, tolerance);
        if (Math.Abs(distance) <= resolution)
            throw new ArithmeticException("The displacement is below the resolution of the supports.");
        var supports = ReadPlanarFaceSupports(new bool[_faces.Length], origin, resolution, cancellationToken);
        if (IsConvexCell(supports, origin, resolution, cancellationToken))
            return BuildConvexPlanarOffset(supports, origin, distance, tolerance, resolution, cancellationToken);
        if (!allowNonconvexPrism || distance >= 0 || ReadStraightPolygonalPrism(origin, cancellationToken) is not { } prism)
            throw new NotSupportedException("The planar boundary is not a single convex cell.");
        if (ReadMitredPrismCell(supports, prism.Geometry, prism.Frame, opening: -1, origin, -distance, tolerance, resolution,
                cancellationToken) is { } inset)
            return inset.Cell;
        if (ReadSplitPrismCells(supports, prism.Geometry, prism.Frame, bottom: false, top: false, origin, -distance, tolerance,
                resolution, cancellationToken) is not { } split)
            throw new NotSupportedException("The prism has no certified inward solid offset.");
        expectedSolidCount = split.Length;
        return BrepStitcher.Compose(split.Select(piece => piece.Cell).ToArray());
    }

    private Brep BuildConvexPlanarOffset(PlanarCellSupport[] supports, Point3d origin, double distance, double tolerance,
        double resolution, CancellationToken cancellationToken)
    {
        var attributed = Array.Exists(_faces, face => face.MassAttribute.HasValue);
        var groups = attributed ? new int[supports.Length] : null;
        if (GroupCoincidentSupports(supports, resolution, groups) is not { } grouped)
            throw new NotSupportedException("The planar boundary is not a single convex cell.");
        if (distance < 0 && TryGetRectangularInsetWidths(grouped, distance, out var shortest, out var longest))
        {
            // Fully reversed boxes leave no retained faces. A partial reversal leaves unmatched edges.
            if (Math.Abs(shortest) <= resolution || longest < -resolution)
                return CreateEmptyBody(tolerance);
            if (shortest > 0 && shortest <= tolerance)
                throw new InvalidOperationException("The remaining thickness cannot separate the displaced walls at the offset tolerance.");
        }
        List<int>? emitted = attributed ? [] : null;
        var moved = BrepPrimitives.BuildPlanarCell(grouped, origin, distance, tolerance, resolution, cancellationToken, emitted);
        if (groups is null || emitted is null)
            return moved;
        CopyPlanarCellFaceAttributes(moved, groups, grouped.Length, emitted);
        return moved;
    }

    private static bool TryGetRectangularInsetWidths(ReadOnlySpan<PlanarCellSupport> planes, double distance,
        out double shortest, out double longest)
    {
        shortest = double.PositiveInfinity;
        longest = double.NegativeInfinity;
        if (planes.Length != 6)
            return false;

        var paired = 0;
        Span<Vector3d> axes = stackalloc Vector3d[3];
        var axisCount = 0;
        var angularResolution = Math.ScaleB(1, -44);
        for (var i = 0; i < planes.Length; i++)
        {
            if ((paired & (1 << i)) != 0)
                continue;
            var plane = planes[i];
            foreach (var axis in axes[..axisCount])
                if (Math.Abs(axis.Dot(plane.Normal)) > angularResolution)
                    return false;
            var match = i + 1;
            while (match < planes.Length && ((paired & (1 << match)) != 0 ||
                plane.Normal.Add(planes[match].Normal).Length > angularResolution))
                match++;
            if (match == planes.Length)
                return false;
            paired |= 1 << match;
            axes[axisCount++] = plane.Normal;
            var width = plane.Level + planes[match].Level + 2 * distance;
            shortest = Math.Min(shortest, width);
            longest = Math.Max(longest, width);
        }

        return true;
    }

    private void CopyPlanarCellFaceAttributes(Brep moved, int[] groups, int groupCount, List<int> emitted)
    {
        var attributes = new BrepFaceMassAttribute?[groupCount];
        var seen = new bool[groupCount];
        for (var i = 0; i < groups.Length; i++)
        {
            var group = groups[i];
            var attribute = _faces[i].MassAttribute;
            if (!seen[group] || attributes[group] == attribute)
                attributes[group] = attribute;
            else
                attributes[group] = null;
            seen[group] = true;
        }
        for (var i = 0; i < emitted.Count; i++)
            moved._faces[i] = moved._faces[i].WithMassAttribute(attributes[emitted[i]]);
    }
}
