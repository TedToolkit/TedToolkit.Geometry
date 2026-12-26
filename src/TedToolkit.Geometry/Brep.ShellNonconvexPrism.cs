// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mitred inward shell with an unmoved opening in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellNonconvexPrism(PlanarCellSupport[] original, ReadOnlySpan<BrepFaceId> openings,
        Point3d origin, double wall, double tolerance, double resolution, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (openings.Length > 2 || !HasValidShellOrientation(allowCurvedProof: false, cancellationToken) ||
            ReadStraightPolygonalPrism(origin, cancellationToken) is not { } prism)
            return null;

        var (geometry, frame) = prism;
        if (openings.Length == 2)
            return openings.Contains(geometry.LowerFace) && openings.Contains(geometry.UpperFace)
                ? ShellSplitMitredPrism(original, geometry, frame, true, true, origin, wall, tolerance, resolution, cancellationToken, lineage)
                : null;
        var opening = openings.IsEmpty ? -1 : openings[0].Index;
        return ShellMitredPrism(original, geometry, frame, opening, origin, wall, tolerance, resolution, cancellationToken, lineage)
            ?? (CanShellSplitPrism(geometry, opening) ? ShellSplitMitredPrism(original, geometry, frame,
                opening == geometry.LowerFace.Index, opening == geometry.UpperFace.Index, origin, wall, tolerance,
                resolution, cancellationToken, lineage) : null);
    }

    private (PrismGeometry Geometry, Frame3d Frame)? ReadStraightPolygonalPrism(Point3d origin, CancellationToken cancellationToken)
    {
        if (!CanReadPrismTopology() || GetEdgeVertexBoxSize() is not { } size)
            return null;
        for (var index = 0; index < _faces.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryGetPrismPlane(_faces[index], out var cap, out _) ||
                !Frame3d.TryReadOrthonormalAxes(origin, cap.XAxis, cap.YAxis, out var frame))
                continue;
            PrismGeometry? prism;
            try
            {
                prism = ReadPrismGeometry(frame, size, size * 1e-10, cancellationToken);
            }
            catch (Exception error) when (IsPrismRefusal(error))
            {
                continue;
            }
            if (prism is { } geometry && geometry.Region.Holes.IsEmpty &&
                geometry.Region.Outer.Segments.All(segment => segment is ProfileLine))
                return (geometry, frame);
        }
        return null;
    }

    private Brep? ShellMitredPrism(PlanarCellSupport[] original, PrismGeometry geometry, Frame3d frame, int opening,
        Point3d origin, double wall, double tolerance, double resolution, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (ReadMitredPrismCell(original, geometry, frame, opening, origin, wall, tolerance, resolution,
                cancellationToken) is not { } inset)
            return null;
        return AssembleSinglePortalShell(inset.Cell, opening, inset.Portal, inset.Origins, tolerance, resolution, cancellationToken, lineage);
    }

    private (Brep Cell, int Portal, SupportOffsetLineage Origins)? ReadMitredPrismCell(PlanarCellSupport[] original,
        PrismGeometry geometry, Frame3d frame, int opening, Point3d origin, double wall, double tolerance, double resolution,
        CancellationToken cancellationToken)
    {
        var lower = geometry.Lower + (opening == geometry.LowerFace.Index ? 0 : wall);
        var upper = geometry.Upper - (opening == geometry.UpperFace.Index ? 0 : wall);
        if (!(upper - lower > tolerance))
            return null;

        var stationarySide = -1;
        if (opening >= 0 && opening != geometry.LowerFace.Index && opening != geometry.UpperFace.Index)
        {
            var plane = original[opening];
            var segments = geometry.Region.Outer.Segments;
            for (var i = 0; i < segments.Length; i++)
            {
                var a = segments[i].Start;
                var b = segments[i].End;
                var right = frame.ToWorld(new Vector3d(b.Y - a.Y, a.X - b.X, 0));
                var anchor = frame.ToWorld(new Point3d(a.X, a.Y, geometry.Upper));
                if (right.TryNormalizeDirection(out var normal) &&
                    plane.IsCoincidentWith(new(normal, normal.Dot(anchor.OffsetFrom(origin)), true), resolution))
                {
                    if (stationarySide >= 0)
                        return null;
                    stationarySide = i;
                }
            }
            if (stationarySide < 0)
                return null;
        }

        var zone = Math.Clamp(tolerance / 16, 1e-9, 1);
        Brep cavity;
        try
        {
            var outline = InsetPrismOutline(geometry.Region.Outer, wall, tolerance, cancellationToken, stationarySide);
            if (CanShellSplitPrism(geometry, opening) && outline.HasSelfIntersections(zone, cancellationToken: cancellationToken) is true)
                return null;
            var region = new PlanarProfileRegion(outline, []);
            // Check the entire section. Extending adjoining mitres can otherwise
            // put part of a stationary side outside the original material.
            if (!PlanarProfileBoolean.Combine([region], [geometry.Region], PlanarBooleanOperation.Difference,
                    zone, cancellationToken).IsEmpty)
                return null;
            cavity = BrepPrimitives.CreateProfilePrism(region, frame, lower, upper, zone, tolerance);
        }
        catch (InvalidOperationException)
        {
            // A reversed or non-simple outline belongs to the general offset executive.
            return null;
        }
        catch (ArgumentException error) when (error.ParamName == "region" && CanShellSplitPrism(geometry, opening))
        {
            // The single cell can fail when the shifted neck closes into disjoint contours.
            return null;
        }

        var moved = Array.ConvertAll(original, p => p.IsStationary ? p : p with { Level = p.Level - wall });
        var supports = cavity.ReadPlanarFaceSupports(new bool[cavity._faces.Length], origin, resolution, cancellationToken);
        if (supports.Any(support => MatchRibSupport(moved, support, resolution) < 0))
            return null;
        var inner = ReadShoulderCutOrigins(cavity, moved, supports, resolution, cancellationToken);
        SetMassAttributes(cavity, inner);
        var portal = opening < 0 ? -1 : MatchRibSupport(supports, original[opening], resolution);
        return (cavity, portal, inner);
    }

    private static bool CanShellSplitPrism(PrismGeometry geometry, int opening) =>
        opening < 0 || opening == geometry.LowerFace.Index || opening == geometry.UpperFace.Index;

    private Brep? ShellSplitMitredPrism(PlanarCellSupport[] original, PrismGeometry geometry, Frame3d frame, bool bottom, bool top, Point3d origin,
        double wall, double tolerance, double resolution, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (ReadSplitPrismCells(original, geometry, frame, bottom, top, origin, wall, tolerance, resolution,
                cancellationToken) is not { } cavities)
            return null;
        if (bottom || top)
        {
            var cavity = BrepStitcher.Compose(cavities.Select(item => item.Cell).ToArray());
            var inner = lineage is null ? null : new SupportOffsetLineage(
                cavities.SelectMany(item => item.Origins!.Faces!).ToArray(), cavities.SelectMany(item => item.Origins!.Edges!).ToArray());
            return AssemblePrismCapOpenings(geometry, frame, cavity, bottom, top, tolerance, cancellationToken, inner, lineage);
        }
        var exterior = Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i))).ToArray();
        return InstallFootprintCavities(exterior, cavities, tolerance, cancellationToken, lineage);
    }

    private (Brep Cell, SupportOffsetLineage? Origins)[]? ReadSplitPrismCells(PlanarCellSupport[] original, PrismGeometry geometry,
        Frame3d frame, bool bottom, bool top, Point3d origin, double wall, double tolerance, double resolution,
        CancellationToken cancellationToken)
    {
        var lower = geometry.Lower + (bottom ? 0 : wall);
        var upper = geometry.Upper - (top ? 0 : wall);
        if (!(upper - lower > tolerance))
            return null;

        var zone = Math.Clamp(tolerance / 16, 1e-9, 1);
        var curves = geometry.Region.Outer.Segments.Select(segment => (ICurve3d)new LineSegment3d(
            new(segment.Start.X, segment.Start.Y, 0), new(segment.End.X, segment.End.Y, 0))).ToArray();
        PlanarSheetProfiles section;
        try
        {
            var inset = BrepPrimitives.CreateOffsetProfile(curves, wall, modelTolerance: zone, cancellationToken: cancellationToken);
            section = inset.ReadPlanarSheetProfiles(Frame3d.Identity, zone, cancellationToken);
            if (section.Touching || section.Regions.Length < 2)
                return null;
            section = section with { Regions = PlanarProfileBoolean.NormalizeForExtrusion(section.Regions.AsSpan(), cancellationToken) };
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return null;
        }
        if (section.Regions.Length < 2 ||
            section.Regions.Any(region => !region.Holes.IsEmpty || region.Outer.Segments.Any(segment => segment is not ProfileLine)))
            return null;

        // consumed.rs::bridge_cut continues each shoulder across a consumed neck.
        // Disjoint contours can retain intermediate offset nodes on that support.
        // Build a single wall before assigning the contributing trimmed spans.
        var regions = section.Regions.Select(JoinShoulders).ToArray();
        if (!PlanarProfileBoolean.Combine(regions, [geometry.Region], PlanarBooleanOperation.Difference,
                zone, cancellationToken).IsEmpty)
            return null;

        var moved = Array.ConvertAll(original, support => support.IsStationary ? support : support with { Level = support.Level - wall });
        var groups = new int[original.Length];
        if (GroupCoincidentSupports(moved, resolution, groups) is not { } planes)
            return null;
        var cavities = new (Brep Cell, SupportOffsetLineage? Origins)[regions.Length];
        for (var i = 0; i < cavities.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cell = BrepPrimitives.CreateProfilePrism(regions[i], frame, lower, upper, zone, tolerance);
            var supports = cell.ReadPlanarFaceSupports(new bool[cell._faces.Length], origin, resolution, cancellationToken);
            var emitted = supports.Select(support => MatchRibSupport(planes, support, resolution)).ToList();
            if (emitted.Any(index => index < 0))
                return null;
            var origins = new SupportOffsetLineage();
            origins.ReadPlanar(this, cell, groups, emitted);
            LimitSplitPrismOrigins(cell, supports, frame.ZAxis, origin, resolution, origins);
            SetMassAttributes(cell, origins);
            cavities[i] = (cell, origins);
        }
        return cavities;

        PlanarProfileRegion JoinShoulders(PlanarProfileRegion region)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var nodes = region.Outer.Segments.Select(segment => segment.Start).ToArray();
            // JoinStraightRuns allows three times its input distance, including across the loop seam.
            var corners = PlanarProfileFitting.JoinStraightRuns(nodes, resolution / 3);
            if (corners.Length == nodes.Length)
                return region;
            var sides = corners.Select((point, i) => new ProfileLine(point, corners[(i + 1) % corners.Length]));
            return new(new([.. sides]), []);
        }
    }

    private void LimitSplitPrismOrigins(Brep cell, PlanarCellSupport[] supports, Vector3d sweepAxis, Point3d origin,
        double resolution, SupportOffsetLineage origins)
    {
        var faces = origins.Faces!;
        for (var i = 0; i < faces.Length; i++)
        {
            // Disconnected side walls can occupy the same support. Compare their trimmed spans
            // along the side wall to identify which original walls supply each cavity face.
            var across = sweepAxis.Cross(supports[i].Normal);
            if (faces[i].Length < 2 || across.Length < 1e-12 || !across.TryNormalizeDirection(out var direction))
                continue;
            var inset = Project(cell, i, direction);
            faces[i] = faces[i].Where(source =>
            {
                var input = Project(this, source, direction);
                return Math.Min(inset.Max, input.Max) - Math.Max(inset.Min, input.Min) > resolution;
            }).ToArray();
        }

        var edges = origins.Edges!;
        for (var i = 0; i < edges.Length; i++)
        {
            var sides = cell.GetRadialEdgeUses(new(i));
            if (sides.Length != 2 || edges[i].Length == 0)
                continue;
            var first = faces[sides[0].Face.Index];
            var second = faces[sides[1].Face.Index];
            edges[i] = edges[i].Where(source =>
            {
                var uses = GetRadialEdgeUses(new(source));
                var a = uses[0].Face.Index;
                var b = uses[1].Face.Index;
                return first.Contains(a) && second.Contains(b) || first.Contains(b) && second.Contains(a);
            }).ToArray();
        }

        ParameterInterval Project(Brep body, int face, Vector3d direction)
        {
            var vertices = body.GetFaceBoundary(body._faces[face]).Vertices;
            var low = double.PositiveInfinity;
            var high = double.NegativeInfinity;
            foreach (var id in vertices)
            {
                var dot = body.GetVertex(id).Point.GetSignedProjection(origin, direction);
                low = Math.Min(low, dot);
                high = Math.Max(high, dot);
            }
            return new(low, high);
        }
    }
}
