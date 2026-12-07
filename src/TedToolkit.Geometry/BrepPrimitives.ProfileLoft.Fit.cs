// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the layer fitting and face traces in primitive/primitive_creation/p3/construct.rs and skin_sources.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private static LoftSheetResult CreateProfileLoft(BSplineCurve[][] sections, int degree, StationSweepEnds ends,
        double tolerance, CancellationToken cancellationToken, bool trace = false)
    {
        if (degree is < 1 or > 3)
            throw new ArgumentOutOfRangeException(nameof(degree));

        var (layers, regions) = PrepareProfileLoft(sections, tolerance, cancellationToken);
        var prepared = Array.ConvertAll(layers, PrepareLoftLayer);
        var surfaces = Fit([]);
        if (regions is not null)
        {
            var planes = Array.ConvertAll(regions, region => region.Plane);
            if (ends == StationSweepEnds.Capped && planes.All(plane => plane.Normal.Cross(planes[0].Normal).Length <= 1e-12 &&
                    planes[0].Contains(plane.Origin, tolerance)))
                throw new ArgumentException("A coplanar loft cannot be capped.", nameof(sections));
            if (LoftSlabParameters(planes, surfaces, tolerance) is { } sites)
            {
                try
                {
                    surfaces = Fit(sites);
                }
                catch (Exception failure) when (failure is ArgumentException or ArithmeticException)
                {
                    // Retain the chord-length fit when the plane distances do not give a usable interpolation.
                }
            }
        }

        return BuildProfileLoft(surfaces, prepared, regions?[0].Parents ?? [-1], ends, tolerance, trace, cancellationToken);

        BSplineSurface[] Fit(ReadOnlySpan<double> sites)
        {
            var fitted = new BSplineSurface[prepared.Length];
            var options = new SurfaceLoftOptions(Degree: degree, AssumeCompatibleSections: true);
            for (var i = 0; i < fitted.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                fitted[i] = BSplineSurface.CreateLoft(Array.ConvertAll(prepared[i], loop => loop.Curve), options, sites).Surface;
            }
            return fitted;
        }
    }

    private static JoinedLoftLoop[] PrepareLoftLayer(JoinedLoftLoop[] sections)
    {
        sections = NormalizeLoftLayer(sections);
        var degree = sections.Max(loop => loop.Curve.Degree);
        var curves = Array.ConvertAll(sections, loop => loop.Curve.ElevateDegree(degree));
        var rational = curves.Any(curve => !curve.Weights.IsEmpty);
        var knotTolerance = (curves[0].DomainEnd - curves[0].DomainStart) / 1000;
        var (knots, edits) = BSplineCurve.PlanKnotAlignment(curves, degree, knotTolerance);
        var result = new JoinedLoftLoop[sections.Length];
        for (var i = 0; i < result.Length; i++)
        {
            var section = sections[i];
            var curve = curves[i];
            var breaks = section.Breaks;
            if (edits[i].Snapped is { } snapped)
                breaks = Array.ConvertAll(breaks, value => snapped[curve.Knots.BinarySearch(value)]);
            result[i] = section with { Curve = curve.ApplyKnotAlignment(edits[i], knots, rational, nameof(sections)), Breaks = breaks };
        }
        return result;
    }

    private static JoinedLoftLoop[] NormalizeLoftLayer(JoinedLoftLoop[] sections)
    {
        if (sections.All(loop => loop.Curve.DomainEnd == sections[0].Curve.DomainEnd))
            return sections;
        ParameterInterval unit = new(0, 1);
        return Array.ConvertAll(sections, loop =>
        {
            var mapped = new double[loop.Breaks.Length];
            SplineKnots.MapAffine(loop.Breaks, mapped, loop.Curve.DomainStart, loop.Curve.DomainEnd, unit);
            return loop with { Curve = loop.Curve.Reparameterize(unit), Breaks = mapped };
        });
    }

    private static LoftSheetResult BuildProfileLoft(BSplineSurface[] surfaces, JoinedLoftLoop[][] layers, int[] parents,
        StationSweepEnds ends, double tolerance, bool trace, CancellationToken cancellationToken)
    {
        var boundary = new SolidBoundary();
        var start = new List<BrepEdgeId?>();
        var end = new List<BrepEdgeId?>();
        var sources = ImmutableArray.CreateBuilder<ImmutableArray<int>>();
        var faceStarts = new int[surfaces.Length + 1];
        var watertightInU = true;
        var watertightInV = true;
        for (var layer = 0; layer < surfaces.Length; layer++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var surface = surfaces[layer];
            var (u, v) = ReadNaturalFaceBreaks(surface, SurfaceContinuityLevel.G1);
            var (patches, hasPoleSplit) = PartitionNaturalFaces(surface, u, v, tolerance, cancellationToken);
            if (patches.Any(IsStationaryLoftStrip))
                throw new InvalidOperationException("A loft wall has no extent along the loft direction.");
            var closedV = surface.CreateIsoCurveAtV(v[0]).FitsAlignedCurve(surface.CreateIsoCurveAtV(v[^1]), tolerance);
            var closedU = ends != StationSweepEnds.Capped &&
                surface.CreateIsoCurveAtU(u[0]).FitsAlignedCurve(surface.CreateIsoCurveAtU(u[^1]), tolerance);
            watertightInU &= closedU;
            watertightInV &= closedV;
            if (hasPoleSplit)
            {
                var rims = AddNaturalFaces(boundary, patches, surface.ActiveSurfaceBounds, closedU, closedV, tolerance, cancellationToken);
                start.AddRange(rims.Start);
                end.AddRange(rims.End);
                if (trace)
                    foreach (var patch in patches)
                    {
                        var span = patch.ActiveSurfaceBounds.V;
                        sources.Add(TraceLoftSpan(layers[layer], span.Min, span.Max));
                    }
                faceStarts[layer + 1] = boundary.FaceCount;
                continue;
            }
            var profile = CreateLoftBandProfile(surface, v, closedV);
            var band = new BSplineSurface[v.Length - 1];
            var patchIndex = 0;
            CurveSweepStation? first = null;
            CurveSweepStation? previous = null;
            for (var i = 1; i < u.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                for (var j = 1; j < v.Length; j++)
                {
                    band[j - 1] = patches[patchIndex++].Reparameterize(new(0, 0, 1, 1));
                    if (trace)
                        sources.Add(TraceLoftSpan(layers[layer], v[j - 1], v[j]));
                }
                // Build each shared rim once. A coincident terminal wire reuses the initial rim,
                // and a closed profile uses the same rail at both ends of its transverse range.
                first ??= AddCurveSweepStation(boundary, profile, ReadSections(band, atStart: true), tolerance);
                previous ??= first;
                var final = i == u.Length - 1;
                var next = final && closedU ? first : AddLoftStation(boundary, profile, band, previous, tolerance);
                AddCurveSweepBand(boundary, profile, band, previous, next, collapseTolerance: tolerance);
                previous = next;
            }
            start.AddRange(first!.Edges);
            end.AddRange(previous!.Edges);
            faceStarts[layer + 1] = boundary.FaceCount;
        }

        var wallCount = boundary.FaceCount;
        if (ends == StationSweepEnds.Capped)
        {
            if (!watertightInV)
                throw new ArgumentException("Capping a loft requires closed end loops.");
            AddLoftCap(boundary, start, reverseRim: false, tolerance);
            AddLoftCap(boundary, end, reverseRim: true, tolerance);
        }
        if (ends == StationSweepEnds.Joined && (!watertightInU || !watertightInV))
            throw new InvalidOperationException("Joining the loft requires matching terminal profiles and closed transverse loops.");

        cancellationToken.ThrowIfCancellationRequested();
        var unclassified = boundary.BuildSweep();
        if (watertightInU && watertightInV && unclassified.IsManifoldSolid)
            unclassified = BuildJoinedLoftRegions(boundary, unclassified, faceStarts, parents);
        else if (ends == StationSweepEnds.Capped && unclassified.IsManifoldSolid &&
            unclassified.GetShellVolumeSign(unclassified.Regions[0].Shells[0]) < 0)
            unclassified = boundary.Build(reverseExterior: true);
        var body = BrepStitcher.OrientTrimmedSurfaces(unclassified, unifyOnly: !unclassified.IsManifoldSolid,
            modelTolerance: tolerance).Body.PromotePlanarSkinWalls(wallCount, cancellationToken);
        if (body.Faces.Length == 0 || ends != StationSweepEnds.Open && !body.IsManifoldSolid)
            throw new InvalidOperationException("The loft did not produce the required sheet or solid.");
        return new(body, sources.ToImmutable());
    }

    private static CurveSweepStation AddLoftStation(SolidBoundary boundary, SweepProfile profile, BSplineSurface[] band,
        CurveSweepStation previous, double tolerance)
    {
        var shared = new BrepVertexId?[profile.Vertices.Length];
        var sections = ReadSections(band, atStart: false);
        for (var i = 0; i < band.Length; i++)
            Share(i, sections[i].ControlPoints[0], band[i], band[i].DomainV.Start);
        if (shared.Length > band.Length)
            Share(shared.Length - 1, sections[^1].ControlPoints[^1], band[^1], band[^1].DomainV.End);
        return AddCurveSweepStation(boundary, profile, sections, tolerance, shared);

        void Share(int index, Point3d endPoint, BSplineSurface surface, double v)
        {
            var vertex = previous.Vertices[index];
            var origin = boundary.GetPoint(vertex);
            if (endPoint == origin || endPoint.OffsetFrom(origin).Length <= tolerance &&
                FitsSweepPoint(surface.CreateIsoCurveAtV(v), origin, tolerance))
                shared[index] = vertex;
        }
    }

    private static bool IsStationaryLoftStrip(BSplineSurface surface)
    {
        var width = surface.ControlPointCountV;
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        for (var offset = width; offset < points.Length; offset += width)
            if (!points.Slice(offset, width).SequenceEqual(points[..width]) ||
                !weights.IsEmpty && !weights.Slice(offset, width).SequenceEqual(weights[..width]))
                return false;
        return true;
    }

    private static Brep BuildJoinedLoftRegions(SolidBoundary boundary, Brep draft, int[] faceStarts, int[] parents)
    {
        var shells = new BrepShell[2 * parents.Length];
        var membership = Enumerable.Range(0, parents.Length + 1).Select(_ => new List<BrepShellId>()).ToArray();
        var regions = new BrepRegion[membership.Length];
        for (var layer = 0; layer < parents.Length; layer++)
        {
            var firstFace = faceStarts[layer];
            var count = faceStarts[layer + 1] - firstFace;
            var outward = Enumerable.Range(firstFace, count).Select(i => new BrepFaceUse(new(i), false)).ToArray();
            var inward = Array.ConvertAll(outward, use => new BrepFaceUse(use.Face, true));
            var orientation = draft.GetShellVolumeSign(outward);
            if (orientation == 0)
                throw new InvalidOperationException("The joined loft has a shell with no proved interior.");
            if (orientation < 0)
                (outward, inward) = (inward, outward);

            // Each closed loop bounds its own interior. An inner loop's outward use belongs
            // to the surrounding material, and its inward use bounds a distinct cavity.
            var outerRegion = parents[layer] + 1;
            var innerRegion = layer + 1;
            var outerShell = 2 * layer;
            shells[outerShell] = new(new(outerRegion), outward);
            shells[outerShell + 1] = new(new(innerRegion), inward);
            membership[outerRegion].Add(new(outerShell));
            membership[innerRegion].Add(new(outerShell + 1));
        }
        regions[0] = new(true, membership[0].ToArray());
        for (var i = 1; i < regions.Length; i++)
            regions[i] = new(false, membership[i].ToArray(), isVoid: parents[i - 1] >= 0);
        return boundary.BuildWithShells(shells, regions);
    }

    private static SweepProfile CreateLoftBandProfile(BSplineSurface surface, double[] knots, bool closed)
    {
        var vertices = new Point3d[closed ? knots.Length - 1 : knots.Length];
        for (var i = 0; i < vertices.Length; i++)
            vertices[i] = surface.Evaluate(surface.DomainU.Start, knots[i]);
        var wire = surface.CreateIsoCurveAtU(surface.DomainU.Start);
        var edges = new ProfileEdge[knots.Length - 1];
        for (var i = 0; i < edges.Length; i++)
            edges[i] = new(wire.Extract(new(knots[i], knots[i + 1])), i, (i + 1) % vertices.Length);
        return new(edges, vertices, null, [], [], []);
    }

    private static void AddLoftCap(SolidBoundary boundary, List<BrepEdgeId?> rimIds, bool reverseRim, double tolerance)
    {
        if (rimIds.Any(edge => edge is null))
            throw new ArgumentException("A collapsed loft rim cannot support a planar cap.");
        var curves = rimIds.Select(id => (BSplineCurve)boundary.GetEdge(id!.Value).Curve).ToArray();
        if (!CurveLoops.TryOrder(curves, out var ordering, tolerance) ||
            !CurveLoops.TryGroupPlanarRegions(curves, ordering, out var grouping, tolerance))
            throw new ArgumentException("Capping a loft requires planar closed end loops.");

        var plane = ordering.Plane;
        var chart = Frame3d.FromPlane(plane.Normal, 0).Translate(plane.Origin.OffsetFrom(default));
        // The terminal rim runs forward on its side wall, so its cap must run backward.
        // At the starting rim the side wall already runs backward.
        var swap = reverseRim != grouping.Loops.Curves[0].Reversed;
        var support = swap ? new PlanarSurface3d(chart.Origin, chart.YAxis, chart.XAxis) :
            new PlanarSurface3d(chart.Origin, chart.XAxis, chart.YAxis);
        var index = 0;
        var loopIndex = 0;
        foreach (var regionSize in grouping.RegionLoopCounts)
        {
            var loops = new BrepEdgeUse[regionSize][];
            var domain = Bounds2d.Empty;
            for (var i = 0; i < loops.Length; i++)
            {
                var loop = new BrepEdgeUse[grouping.Loops.CurveCounts[loopIndex++]];
                for (var j = 0; j < loop.Length; j++)
                {
                    var use = grouping.Loops.Curves[index++];
                    var curve = curves[use.CurveIndex];
                    foreach (var point in curve.ControlPoints)
                        if (!plane.Contains(point, tolerance))
                            throw new ArgumentException("A loft end exceeds the planar cap tolerance.");
                    var uv = ProjectCurve(curve, chart, swap);
                    foreach (var point in uv.ControlPoints)
                        domain = domain.Include(new Point2d(point.X, point.Y));
                    loop[j] = new(rimIds[use.CurveIndex]!.Value, use.Reversed, uv);
                }
                if (swap)
                    ReverseLoop(loop);
                loops[i] = loop;
            }
            boundary.AddPlanarFace(support, domain, loops);
        }
    }

    private static ImmutableArray<int> TraceLoftSpan(JoinedLoftLoop[] sections, double min, double max)
    {
        var sources = new SortedSet<int>();
        foreach (var section in sections)
            for (var i = 0; i < section.Sources.Length; i++)
                if (Math.Max(min, section.Breaks[i]) < Math.Min(max, section.Breaks[i + 1]))
                    sources.Add(section.Sources[i]);
        return [.. sources];
    }
}
