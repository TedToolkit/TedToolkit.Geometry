// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the signed shell operation in SolidCore's offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Constructs a hollow wall from a solid, optionally opening selected faces.</summary>
    /// <param name="thickness">The signed normal distance in model units, negative for inward walls
    /// and positive for outward walls. Its magnitude must be between twice the tolerance and 1e6.</param>
    /// <param name="openFaces">Distinct face IDs whose supports stay in place and admit openings.</param>
    /// <param name="tolerance">The positive model-space tolerance, or the body tolerance when positive.</param>
    /// <param name="cancellationToken">Cancels clearance, plane intersections and boundary assembly.</param>
    /// <returns>A manifold body containing the walls. With no openings, the solid contains one or more enclosed cavities.</returns>
    /// <remarks>Supports convex solids with planar polygon faces and straight edges, single-face spheres,
    /// spheres cut by one disk cap, closed ring tori with every face on the same support, and circular cylinders and frusta with disk caps.
    /// Closed inward shells also support a convex planar base with separate convex planar bosses,
    /// cylinders, and frusta attached within planar faces.
    /// A closed inward shell can also retain a vertical Cartesian frustum with one slot toward positive Y and remove its interior
    /// slot ceiling where the inset cone no longer meets the expanded slot on that plane.
    /// Closed inward and outward shells support a convex cylinder with a full constant-radius conic round
    /// at its slanted cap. The offset must retain a positive-radius round and an enclosed cavity.
    /// Inward shells of polygonal prisms with circular through holes can open either cap.
    /// An inward shell can open the equatorial face of a half ring torus with one blind cylindrical drill.
    /// A planar branch on a convex planar base can open at its cap or at a side perpendicular to the attachment.
    /// Inward shells can retain the exterior of consumed planar or rounded ribs that join persistent stock walls.
    /// For straight polygonal extrusions, a single open side can remain stationary when the inset outline stays simple.
    /// An inward shell of a polygonal prism can retain separate cavities when a narrow neck disappears from the inset.
    /// Selecting either or both caps opens the cavities through the selected caps.
    /// A cylindrical base with a parallel cylindrical boss and a concave circular root round supports an inward shell
    /// opened at the boss cap. The displaced boss cylinder must fit within the displaced base's circular outline.
    /// An inward wall on a capped cylinder or frustum can extend into a tangent spherical opening.
    /// On a disk-capped cylinder, selecting both parts of a split hemispherical dome can bridge at the equator
    /// when the continuation meets the sphere past the first band's far edge.
    /// A capsule with a convex quarter-torus bottom round can open at both ends.
    /// The inset extends to the spherical dome and joins the bottom opening by a cylindrical wall.
    /// For an isolated convex edge round beside an open planar cap of rectangular stock, the inset round joins
    /// the opening through a planar bridge.
    /// An inward shell can open the narrow cap of a rectangular solid bordered by four equal mitred rounds.
    /// With a wall thinner than the round radius and thicker than half that radius, a planar step joins each inset round to the opening.
    /// When the wall consumes all four rounds, the inset is rectangular. A narrower opening can retain a planar collar.
    /// A rectangular bar swept along two straight legs and a tangent quarter circle can open at its start cap.
    /// Inward shells can open a curved end of a straight stadium extrusion.
    /// A straight slot with a planar back can open both quarters of its rounded end. The inset side walls
    /// meet the original cylinder and retain the strips between its tangent rails and the crossings.
    /// An inward half-unit wall on a Cartesian ring-cut frame with a half-unit separating floor can open
    /// the positive-X outer ring wall and retain a sealed void inside the frame core.
    /// An inward wall in an orthogonal slab with a rectangular four-facet drain pocket can produce two separated material components.
    /// Coplanar faces must agree on whether they are opened.
    /// The source snapshot and its face IDs remain valid.</remarks>
    /// <exception cref="ArgumentException">The solid is invalid or a face is specified more than once.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The thickness, tolerance or a face ID is invalid.</exception>
    /// <exception cref="NotSupportedException">The source has unsupported geometry or boundary topology.</exception>
    /// <exception cref="BrepOffsetWallsTouchException">Displaced walls touch at a zero-thickness boundary.</exception>
    /// <exception cref="InvalidOperationException">The offset leaves no cavity or walls, or the boundary cannot be joined.</exception>
    /// <exception cref="ArithmeticException">The offset geometry cannot be resolved at the available coordinate precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep Shell(double thickness, ReadOnlySpan<BrepFaceId> openFaces = default, double? tolerance = null,
        CancellationToken cancellationToken = default) => ShellCore(thickness, openFaces, tolerance, cancellationToken);

    internal (Brep Body, (bool Offset, int Source)[][] Faces, int[][] Edges, int?[]? FacesAlongEdges) ShellWithLineage(double thickness,
        ReadOnlySpan<BrepFaceId> openFaces, double? tolerance, CancellationToken cancellationToken)
    {
        var lineage = new ShellLineage(thickness > 0);
        var body = ShellCore(thickness, openFaces, tolerance, cancellationToken, lineage);
        if (lineage.Faces is not { } faces || lineage.Edges is not { } edges)
            throw new NotSupportedException("This shell construction does not report exact topology origins.");
        return (body, faces, edges, lineage.FaceSourcesAlongEdges);
    }

    private Brep ShellCore(double thickness, ReadOnlySpan<BrepFaceId> openFaces, double? tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage = null)
    {
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(Math.Abs(thickness) <= 1e6 && Math.Abs(thickness) >= 2 * reach))
            throw new ArgumentOutOfRangeException(nameof(thickness));
        var open = new bool[_faces.Length];
        foreach (var face in openFaces)
        {
            if ((uint)face.Index >= open.Length)
                throw new ArgumentOutOfRangeException(nameof(openFaces));
            if (open[face.Index])
                throw new ArgumentException("An opening face may only be specified once.", nameof(openFaces));
            open[face.Index] = true;
        }
        cancellationToken.ThrowIfCancellationRequested();
        if (!IsManifoldSolid || GetMaterialCensus() != (1, 0))
            throw new NotSupportedException("Shelling requires one solid with a single exterior boundary.");
        if (openFaces.Length == _faces.Length)
            throw new InvalidOperationException("Opening every face leaves no wall.");

        var sphere = ReadShellSphere();
        var sphericalCap = ReadShellSphericalCap(reach);
        var frustum = ReadCappedConic(reach, cancellationToken);
        var torus = ReadClosedRingTorus(reach);
        var torusPartition = openFaces.IsEmpty ? ReadPartitionedRingTorus(cancellationToken) : null;
        var allowCurvedProof = sphere is not null || sphericalCap is not null || frustum is not null ||
            torus is not null || torusPartition is not null;
        if (allowCurvedProof && torus is null && torusPartition is null)
            RequireShellClearance(thickness, openFaces, allowCurvedProof: true, cancellationToken);

        Brep shell;
        DrilledHalfTorusShell? drilledHalfTorus = null;
        if (sphere is not null)
        {
            shell = ShellSphere(sphere, thickness, reach, cancellationToken);
            lineage?.ReadClosedBoundary(faceCount: 1, edgeCount: 1);
        }
        else if (torus is not null)
        {
            // The radius and clearance of concentric tubes are certified by the analytic offset.
            if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
                throw new ArgumentException("Shelling requires a valid outward solid.");
            shell = ShellRingTorus(torus, thickness, reach, cancellationToken);
            lineage?.ReadClosedBoundary(faceCount: 1, edgeCount: 2);
        }
        else if (torusPartition is not null)
        {
            if (!HasValidPartitionedRingTorusOrientation(cancellationToken))
                throw new ArgumentException("Shelling requires a valid outward solid.");
            shell = ShellPartitionedRingTorus(torusPartition, thickness, reach, cancellationToken);
            lineage?.ReadClosedBoundary(_faces.Length, _edges.Length);
        }
        else if (sphericalCap is not null)
            shell = ShellSphericalCap(sphericalCap, open, thickness, reach, cancellationToken, lineage);
        else if (frustum is not null)
            shell = ShellFrustum(frustum, open, thickness, reach, cancellationToken, lineage);
        else if (openFaces.IsEmpty && TryShellClosedRoundedBox(thickness, reach, cancellationToken, lineage) is { } roundedBox)
        {
            shell = roundedBox;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.IsEmpty && lineage is null &&
                 TryShellPeriodicBore(-thickness, reach, cancellationToken) is { } bored)
        {
            shell = bored;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.IsEmpty && lineage is null &&
                 TryShellSlottedFrustum(-thickness, reach, cancellationToken) is { } slotted)
        {
            shell = slotted;
            allowCurvedProof = true;
        }
        else if (openFaces.IsEmpty &&
                 TryShellClosedSlantedConicRim(thickness, reach, cancellationToken, lineage) is { } slantedRim)
        {
            shell = slantedRim;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
                 ReadTangentSphericalOpening(openFaces[0], -thickness, reach, cancellationToken) is { } tangentOpening)
        {
            if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
                throw new ArgumentException("Shelling requires a valid outward solid.");
            shell = ShellTangentSphericalOpening(tangentOpening, -thickness, reach, cancellationToken);
            lineage?.ReadTangentSphericalOpening(tangentOpening);
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 2 &&
                 TryShellSplitSphericalOpening(openFaces, -thickness, reach, cancellationToken, lineage) is { } splitOpening)
        {
            shell = splitOpening;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 2 &&
                 TryShellRoundedBottomCapsule(openFaces, -thickness, reach, cancellationToken, lineage) is { } roundedCapsule)
        {
            shell = roundedCapsule;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
                 ReadStadiumOpening(openFaces[0], -thickness, reach, cancellationToken) is { } stadium)
        {
            if (!HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
                throw new ArgumentException("Shelling requires a valid outward solid.");
            shell = ShellStadiumOpening(stadium, -thickness, reach, cancellationToken, lineage);
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
                 TryShellDrilledHalfTorus(openFaces[0], -thickness, reach, cancellationToken, lineage is not null) is { } drilledTorus)
        {
            shell = drilledTorus.Body;
            drilledHalfTorus = drilledTorus;
            allowCurvedProof = true;
        }
        else if (lineage is null && thickness < 0 && openFaces.Length == 1 &&
            TryShellOpenRevolvedMeridians(openFaces[0], -thickness, reach, cancellationToken) is { } revolved)
        {
            shell = revolved;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && TryShellHoledOffsetPrism(open, -thickness, reach, cancellationToken, lineage) is { } holed)
        {
            shell = holed;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
            TryShellOpenPlanarBranch(openFaces[0], -thickness, reach, cancellationToken, lineage) is { } openBranch)
            shell = openBranch;
        else if (thickness < 0 && openFaces.Length == 1 &&
            TryShellRoundedBranch(openFaces[0], -thickness, reach, cancellationToken, lineage) is { } roundedBranch)
        {
            shell = roundedBranch;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
                 TryShellRoundedTopOpening(openFaces[0], -thickness, reach, cancellationToken, lineage) is { } roundedTop)
        {
            shell = roundedTop;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
                 TryShellMitredBottomOpening(openFaces[0], -thickness, reach, cancellationToken, lineage) is { } mitredBottom)
        {
            shell = mitredBottom;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
                 TryShellConsumedMitredBottomOpening(openFaces[0], -thickness, reach, cancellationToken, lineage) is { } consumedBottom)
        {
            shell = consumedBottom;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
                 TryShellSweptRectangularOpening(openFaces[0], -thickness, reach, cancellationToken, lineage) is { } sweptOpening)
        {
            shell = sweptOpening;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 2 &&
                 TryShellSplitRoundSlot(openFaces, -thickness, reach, cancellationToken, lineage) is { } splitSlot)
        {
            shell = splitSlot;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.IsEmpty &&
                 TryShellFootprintBranches(-thickness, reach, cancellationToken, lineage) is { } branched)
        {
            shell = branched;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && TryShellConsumedRoundedRibs(open, openFaces, -thickness, reach, cancellationToken, lineage) is { } curvedRibs)
        {
            shell = curvedRibs;
            allowCurvedProof = true;
        }
        else if (thickness < 0 && openFaces.Length == 1 &&
                 TryShellDrainPocket(openFaces[0], -thickness, reach, cancellationToken, lineage) is { } drainPocket)
            shell = drainPocket;
        else if (lineage is null && thickness < 0 && openFaces.Length == 1 &&
                 TryShellAnnularSectorSphericalCut(openFaces[0], -thickness, reach, cancellationToken) is { } annularCut)
        {
            shell = annularCut;
            allowCurvedProof = true;
        }
        else
        {
            if (lineage is null && thickness < 0 && openFaces.Length == 1 &&
                RingCutFloorShell.TryCreate(this, openFaces[0], -thickness, reach, cancellationToken) is { } ringCut)
                return ringCut;

            var (origin, resolution) = ReadPlanarCellFrame(thickness, reach);
            var supports = ReadPlanarFaceSupports(open, origin, resolution, cancellationToken);
            if (!IsConvexCell(supports, origin, resolution, cancellationToken))
            {
                shell = (thickness < 0
                    ? TryShellConsumedRibs(supports, openFaces, origin, -thickness, reach, resolution, cancellationToken, lineage)
                      ?? TryShellNonconvexPrism(supports, openFaces, origin, -thickness, reach, resolution, cancellationToken, lineage)
                    : null) ??
                    throw new NotSupportedException("The nonconvex stock has no certified planar shell construction.");
            }
            else
            {
                var groups = lineage is null ? null : new int[supports.Length];
                var planes = GroupCoincidentSupports(supports, resolution, groups) ??
                    throw new NotSupportedException("Coincident shell supports require the same opening selection.");
                RequireShellClearance(thickness, openFaces, allowCurvedProof: false, cancellationToken);
                List<int>? outerSupports = lineage is null ? null : [];
                List<int>? innerSupports = lineage is null ? null : [];
                var outer = BrepPrimitives.BuildPlanarCell(planes, origin, Math.Max(0, thickness), reach, resolution, cancellationToken, outerSupports);
                var inner = BrepPrimitives.BuildPlanarCell(planes, origin, Math.Min(0, thickness), reach, resolution, cancellationToken, innerSupports);
                lineage?.ReadCells(this, groups!, outer, outerSupports!, inner, innerSupports!);
                shell = BooleanCore(outer, inner, BrepBooleanOperation.Difference, reach, cancellationToken, lineage);
            }
        }

        var (solidCount, voidCount) = shell.GetMaterialCensus();
        if ((openFaces.IsEmpty ? solidCount != 1 || voidCount == 0 : solidCount == 0 || voidCount != 0) ||
            !(drilledHalfTorus is not null ? HasValidDrilledHalfTorusOrientation(drilledHalfTorus, cancellationToken)
                : torusPartition is null ? shell.HasValidShellOrientation(allowCurvedProof, cancellationToken)
                : shell.HasValidPartitionedRingTorusOrientation(cancellationToken)))
            throw new InvalidOperationException("The offset boundaries do not enclose a manifold wall with the requested openings.");
        if (lineage is not null && drilledHalfTorus is not null)
            ReadDrilledHalfTorusLineage(drilledHalfTorus, openFaces[0], lineage, cancellationToken);
        return shell;
    }

    private void RequireShellClearance(double thickness, ReadOnlySpan<BrepFaceId> openFaces, bool allowCurvedProof,
        CancellationToken cancellationToken)
    {
        if (thickness < 0)
        {
            RequireInwardClearance(-thickness, openFaces, cancellationToken);
        }
        else if (!HasValidShellOrientation(allowCurvedProof, cancellationToken))
            throw new ArgumentException("Shelling requires a valid outward solid.");
    }

    private void RequireInwardClearance(double wall, ReadOnlySpan<BrepFaceId> omitted, CancellationToken cancellationToken)
    {
        var room = CheckShellWallRoom(wall, omitted, cancellationToken);
        if (room.Status == ShellWallRoomStatus.Unmeasurable)
            throw new NotSupportedException("The solid's clearance could not be measured.");
        if (room.Status != ShellWallRoomStatus.Room)
            throw new InvalidOperationException("No material clearance was certified for the inward offset.");
    }

    private bool HasValidShellOrientation(bool allowCurvedProof, CancellationToken cancellationToken)
    {
        var solid = CheckOutwardSolid(cancellationToken: cancellationToken);
        return solid.IsOutward || allowCurvedProof && solid.Status == BrepSolidCheckStatus.VolumeUnavailable &&
            HasOutwardWallShells(cancellationToken);
    }

    private (Point3d Origin, double Resolution) ReadPlanarCellFrame(double distance, double tolerance)
    {
        var bounds = Bounds3d.Empty;
        foreach (var vertex in _vertices)
            bounds = bounds.Include(vertex.Point);
        var origin = bounds.Midpoint;
        var resolution = Math.ScaleB(Math.Max(bounds.MaximumLength, Math.Abs(distance)), -43);
        if (!origin.IsFinite || !(resolution > 0 && resolution < tolerance / 8))
            throw new ArithmeticException("The offset is below the resolution of the body coordinates.");
        return (origin, resolution);
    }

    private PlanarCellSupport[] ReadPlanarFaceSupports(bool[] stationary, Point3d origin, double resolution,
        CancellationToken cancellationToken, bool allowHoles = false)
    {
        foreach (var edge in _edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!IsAffineBooleanEdge(edge.Curve) || edge.StartVertex is null || edge.EndVertex is null)
                throw new NotSupportedException("The planar offset requires straight, affine edges with endpoints.");
        }

        var sides = ReadOutwardSides();
        var planes = new PlanarCellSupport[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (sides[i] is not { } reversed || face.Loops.IsEmpty || (!allowHoles && face.Loops.Length != 1) ||
                face.ProceduralBlend is not null || face.ProceduralSweep is not null)
                throw new NotSupportedException("The planar offset requires polygon faces with supported boundary loops.");

            var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
            if (plane is null && (!TryReadPlanarWallSupport(face.Surface, out plane, out _, out var shift) || shift > resolution))
                throw new NotSupportedException("A face lacks a planar support.");
            if (!plane.AxisU.TryNormalizeDirection(out var u) || !plane.AxisV.TryNormalizeDirection(out var v) ||
                !u.Cross(v).TryNormalizeDirection(out var normal))
                throw new ArithmeticException("A wall support has a collapsed normal.");
            if (reversed)
                normal = normal.Scale(-1);
            var outer = GetLoop(face.Loops[0]);
            if (outer.Edges.Length < 3)
                throw new NotSupportedException("A planar offset face requires a polygonal boundary.");
            var anchor = GetEdge(outer.Edges[0].Edge).StartVertex!.Value;
            var level = normal.Dot(GetVertex(anchor).Point.OffsetFrom(origin));
            foreach (var id in face.Loops)
            {
                var loop = GetLoop(id);
                if (loop.Edges.Length < 3 || loop.Edges.Length != loop.TrimCount)
                    throw new NotSupportedException("Each planar offset boundary requires a polygonal loop.");
                foreach (var use in loop.Edges)
                {
                    var edge = GetEdge(use.Edge);
                    var endpoint = use.IsReversed ? edge.EndVertex : edge.StartVertex;
                    if (endpoint is not { } vertex ||
                        Math.Abs(normal.Dot(GetVertex(vertex).Point.OffsetFrom(origin)) - level) > resolution)
                        throw new NotSupportedException("A wall's vertices do not lie on its support plane.");
                }
            }
            planes[i] = new(normal, level, stationary[i]);
        }
        return planes;
    }

    private bool IsConvexCell(PlanarCellSupport[] supports, Point3d origin, double resolution,
        CancellationToken cancellationToken)
    {
        foreach (var support in supports)
        {
            cancellationToken.ThrowIfCancellationRequested();
            foreach (var vertex in _vertices)
                if (support.Normal.Dot(vertex.Point.OffsetFrom(origin)) - support.Level > resolution)
                    return false;
        }
        return true;
    }

    private static PlanarCellSupport[]? GroupCoincidentSupports(PlanarCellSupport[] supports, double resolution, int[]? groups = null)
    {
        var planes = new List<PlanarCellSupport>(supports.Length);
        for (var i = 0; i < supports.Length; i++)
        {
            var support = supports[i];
            var duplicate = planes.FindIndex(candidate => candidate.IsCoincidentWith(support, resolution));
            if (duplicate < 0)
            {
                duplicate = planes.Count;
                planes.Add(support);
            }
            else if (planes[duplicate].IsStationary != support.IsStationary)
                return null;
            if (groups is not null)
                groups[i] = duplicate;
        }
        return planes.ToArray();
    }
}

internal readonly record struct PlanarCellSupport(Vector3d Normal, double Level, bool IsStationary)
{
    internal bool IsCoincidentWith(PlanarCellSupport other, double resolution) =>
        Normal.Dot(other.Normal) > 0 && Normal.Cross(other.Normal).Length <= Math.ScaleB(1, -44) &&
        Math.Abs(Level - other.Level) <= resolution;
}
