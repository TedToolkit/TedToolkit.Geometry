// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the independent face-sheet and stitch sequence in solidcore-ops/src/offset/surface.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Offsets selected faces independently and sews the displaced edges that still meet.</summary>
    /// <param name="faces">Distinct face IDs in the desired output order.</param>
    /// <param name="distance">The signed offset, with magnitude at most 1e6. Zero copies the faces.</param>
    /// <param name="tolerance">The finite positive distance for sewing the offset faces.</param>
    /// <returns>The combined offset body and whether it closes as a manifold solid.</returns>
    /// <remarks>Nonzero distances support planar faces, circular cylinders, spheres, certified spherical patches,
    /// and circular cones and ring tori with spline UV trims. Open horn and spindle sheets also support offsets
    /// on proven outward, single-arc rectangular charts. General spline faces use a certified normal offset
    /// and lift their regular UV trims onto the resulting spline. Certified rolling-ball offsets retain their
    /// definitions. A shrinking cone can cut its trim loops at its
    /// new apex. Expanding a cone with a periodic apex adds a spherical cap. An open toroidal patch can cross
    /// the axis or acquire a single collapsed isoparametric boundary during offset. An isolated open
    /// face offsets along its natural normal. An isolated face that already encloses a solid offsets along its
    /// exterior normal.</remarks>
    /// <exception cref="ArgumentException">The face selection is empty, repeated, or outside this snapshot.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">An offset collapses or inverts a radial face, or a spline sheet
    /// offset cannot be certified regular.</exception>
    /// <exception cref="NotSupportedException">The offset geometry or the outward face side cannot be determined.</exception>
    public (Brep Body, bool IsClosed) OffsetSurfaces(ReadOnlySpan<BrepFaceId> faces, double distance, double tolerance) =>
        BrepStitcher.StitchAtTolerance(GatherOffsetSurfaces(faces, distance, tolerance), tolerance);

    internal (Brep Body, bool IsClosed, int[] Faces, int[][] Edges) OffsetSurfacesWithLineage(ReadOnlySpan<BrepFaceId> faces,
        double distance, double tolerance)
    {
        var source = new OffsetSurfaceOrigins(trackVertices: false);
        var gathered = GatherOffsetSurfaces(faces, distance, tolerance, source);
        var (body, closed, keptFaces, joinedEdges) = BrepStitcher.StitchWithLineage(gathered, tolerance);
        return (body, closed, Array.ConvertAll(keptFaces, index => source.Faces[index]),
            Array.ConvertAll(joinedEdges, origins => origins.Select(index => source.Edges[index])
                .Where(index => index >= 0).Distinct().Order().ToArray()));
    }

    internal (Brep Body, int[] Faces, int[] Edges, int[] Vertices, (int Source, int Target)[] VertexCopies) GatherOffsetSurfacesWithProvenance(
        ReadOnlySpan<BrepFaceId> faces, double distance, double tolerance, bool trackVertexOrigins)
    {
        var source = new OffsetSurfaceOrigins(trackVertexOrigins);
        var gathered = GatherOffsetSurfaces(faces, distance, tolerance, source, trackApplicationCopies: true);
        return (gathered, source.Faces.ToArray(), source.Edges.ToArray(), source.Vertices?.ToArray() ?? [],
            source.VertexCopies.ToArray());
    }

    private Brep GatherOffsetSurfaces(ReadOnlySpan<BrepFaceId> faces, double distance, double tolerance,
        OffsetSurfaceOrigins? source = null, bool trackApplicationCopies = false)
    {
        if (!(Math.Abs(distance) <= 1e6))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (faces.IsEmpty)
            throw new ArgumentException("Select at least one face.", nameof(faces));

        var selected = new bool[_faces.Length];
        foreach (var id in faces)
        {
            if ((uint)id.Index >= (uint)selected.Length || selected[id.Index])
                throw new ArgumentException("Select distinct face IDs from this body.", nameof(faces));
            selected[id.Index] = true;
        }

        Array.Clear(selected);
        var sheets = new Brep[faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var id = faces[i];
            selected[id.Index] = true;
            var part = BrepStitcher.KeepFaces(this, selected, out var edgeMap, out var vertexMap,
                keepRadialOrder: true, keepWires: false);
            selected[id.Index] = false;

            var face = part._faces[0];
            part._faces[0] = face.WithLoops(face.Loops.ToArray(), firstSideIsReversed: false);
            var sheet = new Brep(part._vertices, part._edges, part._loops, part._faces,
                [new(new(0), [new(new(0), false), new(new(0), true)])], [new(true, [new(0)])],
                part._authoredRadialUses, tolerance: Tolerance);
            if (sheet._edges.Length > 0 && sheet.IsClosedManifold)
                sheet = CloseOffsetFace(sheet);
            var reverseNormal = sheet.IsManifoldSolid && sheet.ReadOutwardFaceUse(new(0)).IsReversed;
            var lineage = source is null ? null : new DetachedOffsetLineage(id.Index, edgeMap,
                source.Vertices is null ? null : vertexMap, trackApplicationCopies);
            sheets[i] = distance == 0 ? sheet : OffsetFaceSheet(sheet, reverseNormal ? -distance : distance, tolerance, lineage: lineage);
            if (lineage is not null)
            {
                var applicationEdges = lineage.ApplicationEdges ?? lineage.Edges;
                if (trackApplicationCopies &&
                    (lineage.Faces.Count != sheets[i].Faces.Length || applicationEdges.Count != sheets[i].Edges.Length ||
                     lineage.ApplicationEdges is null && (HasRepeatedOrigins(lineage.Faces) || HasRepeatedOrigins(lineage.Edges))))
                    throw new NotSupportedException("This detached offset cannot identify exact application provenance events.");
                source!.Faces.AddRange(lineage.Faces);
                source.Edges.AddRange(applicationEdges);
                if (source.Vertices is { } vertices)
                {
                    if (lineage.Vertices!.Count != sheets[i].Vertices.Length)
                        throw new NotSupportedException("This detached offset cannot identify exact vertex application events.");
                    var first = vertices.Count;
                    vertices.AddRange(lineage.Vertices);
                    source.VertexCopies.AddRange(lineage.VertexCopies.Select(pair => (pair.Source, first + pair.Target)));
                }
            }
        }
        return BrepStitcher.Gather(sheets);
    }

    private static bool HasRepeatedOrigins(List<int> origins)
    {
        var seen = new HashSet<int>();
        foreach (var origin in origins)
            if (origin >= 0 && !seen.Add(origin))
                return true;
        return false;
    }

    private sealed class DetachedOffsetLineage(int face, Dictionary<BrepEdgeId, BrepEdgeId> edgeMap,
        Dictionary<BrepVertexId, BrepVertexId>? vertexMap, bool trackApplicationCopies)
    {
        internal List<int> Faces { get; } = [face];
        internal List<int> Edges { get; } = [..edgeMap.OrderBy(entry => entry.Value.Index).Select(entry => entry.Key.Index)];
        internal List<int>? Vertices { get; } = vertexMap?.OrderBy(entry => entry.Value.Index).Select(entry => entry.Key.Index).ToList();
        internal List<(int Source, int Target)> VertexCopies { get; } = [];
        internal bool TrackApplicationCopies { get; } = trackApplicationCopies;
        internal IReadOnlyList<int>? ApplicationEdges { get; set; }
    }

    private sealed class OffsetSurfaceOrigins(bool trackVertices)
    {
        internal List<int> Faces { get; } = [];
        internal List<int> Edges { get; } = [];
        internal List<int>? Vertices { get; } = trackVertices ? [] : null;
        internal List<(int Source, int Target)> VertexCopies { get; } = [];
    }

    private static Brep CloseOffsetFace(Brep sheet)
    {
        // A periodic face can already enclose space before any boundary sewing takes place.
        var outward = new BrepFaceUse(new(0), false);
        var sign = sheet.GetShellVolumeSign([outward]);
        if (sign == 0)
            throw new InvalidOperationException("The closed offset face encloses no certifiable volume.");
        if (sign < 0)
            outward = outward with { IsReversed = true };
        var inward = outward with { IsReversed = !outward.IsReversed };
        return new Brep(sheet._vertices, sheet._edges, sheet._loops, sheet._faces,
            [new(new(0), [outward]), new(new(1), [inward])], [new(true, [new(0)]), new(false, [new(1)])],
            sheet._authoredRadialUses, tolerance: sheet.Tolerance);
    }

    private static Brep OffsetFaceSheet(Brep sheet, double distance, double tolerance, CancellationToken cancellationToken = default,
        DetachedOffsetLineage? lineage = null, BrepFaceId? sphericalCollapseFace = null)
    {
        var face = sheet._faces[0];
        if (face.ProceduralBlend is { } procedural)
        {
            var offset = procedural.CreateOffset(distance, tolerance);
            if (offset is null)
                throw new InvalidOperationException("The offset collapses the round onto its spine.");
            if (offset is not ProceduralBlendSurface3d round)
                throw new NotSupportedException("This procedural offset has no certified spline form for trimming.");
            var moved = sheet.ReplaceRegularOffsetChart(round.NurbsForm, label: null, sheet.TryReadOffsetSplineSides(face));
            return moved.WithProceduralBlend(new(0), round);
        }
        if (face.SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Line or ExactRoundClass.Circle or ExactRoundClass.Point } exact)
        {
            var moved = ExactRoundBuilder.CreateExactRoundOffset(exact, face.NurbsForm, distance, tolerance) ??
                throw new InvalidOperationException("The offset collapses the round onto its spine.");
            return sheet.ReplaceRegularOffsetChart(moved.Form, moved.Definition, sheet.TryReadOffsetSplineSides(face));
        }
        if (face.SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Chord })
        {
            // An offset chord lies in a displaced plane with new setbacks on its offset supports.
            sheet._faces[0] = face.WithSurfaceLabel(null);
            face = sheet._faces[0];
        }
        if (face.ProceduralSweep is not null)
            throw new NotSupportedException("The procedural surface has no exact face offset implementation.");
        if (face.TryGetBallPatch(out var ball))
        {
            if (!ball.TryReadOffsetRadius(distance, out var radius))
                throw new NotSupportedException("The spherical patch has no regular orientation at its midpoint.");
            return OffsetSphericalFace(ball.Label.Center, ball.Label.Radius, radius);
        }
        var surface = face.Surface;
        var bounds = surface.ActiveSurfaceBounds;
        var (point, du, dv) = surface.EvaluateWithDerivatives(bounds.U.Evaluate(.37), bounds.V.Evaluate(.41));
        if (!du.Cross(dv).TryNormalizeDirection(out var normal))
            throw new NotSupportedException("The offset face has no regular orientation at its interior sample.");
        if (face.Plane is not null || surface.IsPlanar())
            return sheet.Translate(normal.Scale(distance));
        if (sheet.TryOffsetNonRingToroidalFace(distance, tolerance, cancellationToken) is { } restrictedTorus)
            return restrictedTorus;

        return surface.RecognizeAnalyticSupport(torusClearance: 0) switch
        {
            SphereSurface3d sphere => OffsetSphericalFace(sphere.Frame.Origin, sphere.Radius,
                sphere.Radius + Math.CopySign(1, normal.Dot(point.OffsetFrom(sphere.Frame.Origin))) * distance),
            CylinderSurface3d cylinder => OffsetCylindricalFace(sheet, point, normal, distance, cylinder.Frame, cylinder.Radius),
            ConeSurface3d cone => sheet.OffsetConicalFace(cone, point, normal, distance, lineage),
            TorusSurface3d torus => sheet.OffsetToroidalFace(torus, point, normal, distance, lineage),
            _ => sheet.OffsetSplineFace(distance, tolerance, cancellationToken),
        };

        Brep OffsetSphericalFace(Point3d center, double originalRadius, double offsetRadius)
        {
            var scale = offsetRadius / originalRadius;
            // Thickening cannot close the sheet across a spherical cap whose offset loses its radius (#13704).
            if (sphericalCollapseFace is { } source && double.IsFinite(scale) && scale <= TransformEffectiveZero)
                throw new BrepOffsetRadiusCollapseException(source, distance, originalRadius);
            return ScaleSphericalOffset(sheet, center, scale);
        }
    }

    private static Brep OffsetCylindricalFace(Brep sheet, Point3d point, Vector3d normal, double distance, Frame3d frame,
        double initialRadius)
    {
        var relative = point.OffsetFrom(frame.Origin);
        var radial = relative.Subtract(frame.ZAxis.Scale(relative.Dot(frame.ZAxis)));
        var radius = initialRadius + Math.CopySign(1, normal.Dot(radial)) * distance;
        var scale = radius / initialRadius;
        if (!(scale > TransformEffectiveZero))
            throw new InvalidOperationException("The offset would collapse or invert the face radius.");

        var moved = sheet.Transform(CreateRadialScale(frame, scale));
        moved._faces[0] = moved._faces[0].WithSurfaceLabel(new CylinderFaceLabel(frame, radius));
        return moved;
    }

    internal static Transform3d CreateRadialScale(Frame3d frame, double scale)
    {
        var axis = frame.ZAxis;
        var origin = frame.Origin.OffsetFrom(default);
        return new(origin.Subtract(RadialScale(origin)).AsPoint(),
            RadialScale(new(1, 0, 0)), RadialScale(new(0, 1, 0)), RadialScale(new(0, 0, 1)));

        Vector3d RadialScale(Vector3d value) => value.Scale(scale).Add(axis.Scale((1 - scale) * value.Dot(axis)));
    }

    private static Brep ScaleSphericalOffset(Brep sheet, Point3d center, double scale)
    {
        if (!(scale > TransformEffectiveZero))
            throw new InvalidOperationException("The offset would collapse or invert the face radius.");
        return sheet.Scale(new(scale, scale, scale), center);
    }
}
