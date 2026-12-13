// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology construction in topology/brep/p10.rs and the radial decoding in solidcore-convert.

using System.Diagnostics.CodeAnalysis;
using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry.Convert;

public static partial class LegacyBrepFileReader
{
    private static readonly ConditionalWeakTable<BrepFace, ISurface3d> StoredFaceSurfaces = new();
    private static readonly ConditionalWeakTable<Brep, StoredSpatialConic?[]> StoredSpatialConics = new();

    private sealed record StoredSpatialConic(BrepEdge Edge, LegacyConicCurve Source);

    /// <summary>Gets the decoded typed surface bound to this immutable face by the standalone version-42 reader.</summary>
    /// <param name="face">The face to look up by identity.</param>
    /// <param name="surface">The retained source surface when the face has one.</param>
    /// <returns>Whether the original face instance carries a supported decoded surface.</returns>
    internal static bool TryGetStoredFaceSurface(BrepFace face, [NotNullWhen(true)] out ISurface3d? surface) =>
        StoredFaceSurfaces.TryGetValue(face, out surface);

    /// <summary>Gets the decoded angular conic bound to the original standalone version-42 body and edge slot.</summary>
    /// <param name="body">The original immutable body.</param>
    /// <param name="id">The edge slot used by the file writer.</param>
    /// <param name="conic">The retained carrier when the edge keeps its written geometry and clock.</param>
    /// <returns>Whether the edge keeps the decoded angular conic carrier.</returns>
    internal static bool TryGetStoredSpatialConic(Brep body, BrepEdgeId id, [NotNullWhen(true)] out LegacyConicCurve? conic)
    {
        conic = null;
        if (!StoredSpatialConics.TryGetValue(body, out var stored) || stored[id.Index] is not { } binding)
            return false;
        var edge = body.GetEdge(id);
        if (!ReferenceEquals(edge.Curve, binding.Edge.Curve) || edge.Interval != binding.Edge.Interval ||
            edge.StartVertex != binding.Edge.StartVertex || edge.EndVertex != binding.Edge.EndVertex ||
            !Equals(edge.CurveLabel, binding.Edge.CurveLabel))
            return false;
        conic = binding.Source;
        return true;
    }

    private static Brep Build(Tables data, bool retainStoredTypedGeometry = false)
    {
        var tolerance = ReadBodyZone(data);
        var vertices = Array.ConvertAll(data.Vertices, row => new BrepVertex(row.Point) { Tolerance = Math.Max(tolerance, row.Tolerance) });
        var edges = new BrepEdge[data.Edges.Length];
        StoredSpatialConic?[]? storedConics = null;
        var wireUses = new List<BrepEdgeId>?[data.Shells.Length];
        for (var i = 0; i < edges.Length; i++)
        {
            var row = data.Edges[i];
            var source = At(data.Curves, row.Curve, "edge curve");
            var conic = source as LegacyConicCurve;
            var curve = conic?.Spline ?? source;
            var analytic = conic?.AnalyticGeometry;
            var label = analytic is Circle3d or Ellipse3d ? analytic : null;
            if (row.Interval.Length <= 0 || row.Interval.Min < curve.DomainStart || row.Interval.Max > curve.DomainEnd)
                throw Invalid("An edge interval lies outside its curve.");
            edges[i] = new(curve, row.Interval, ReadVertex(row.Start), ReadVertex(row.End))
            {
                Tolerance = Math.Max(tolerance, row.Tolerance),
                CurveLabel = label,
            };
            if (retainStoredTypedGeometry && label is not null &&
                conic is { Kind: LegacyConicKind.Circle or LegacyConicKind.Ellipse })
                (storedConics ??= new StoredSpatialConic?[edges.Length])[i] = new(edges[i], conic);

            if (data.EdgeUses.Length == 0)
                continue;
            var primary = data.EdgeUses[DecodeUse(row.Primary, data.EdgeUses.Length)];
            if (primary.Kind == 2)
            {
                if (primary.Entity != (ulong)i)
                    throw Invalid("A primary wire use belongs to another edge.");
                (wireUses[Index(primary.Owner, wireUses.Length, "wire shell")] ??= []).Add(new(i));
            }
        }

        var (shells, regions) = BuildShells(data, wireUses);
        var firstUse = new bool?[data.Faces.Length];
        foreach (var region in regions)
            foreach (var shell in region.Shells)
                foreach (var use in shells[shell.Index].Faces)
                    firstUse[use.Face.Index] ??= use.IsReversed;

        var uses = new BrepEdgeUseReference?[data.EdgeUses.Length];
        var keptTrims = new bool[uses.Length];
        var loops = new BrepLoop[data.Loops.Length];
        var faces = new BrepFace[data.Faces.Length];
        for (var i = 0; i < faces.Length; i++)
        {
            var row = data.Faces[i];
            var archived = At(data.Surfaces, row.Surface, "face surface");
            var domain = row.Domain;
            if (!domain.IsValid || domain.Width <= 0 || domain.Height <= 0)
                throw Invalid("A face has an invalid parameter domain.");
            var surface = ReadFaceSpline(archived, domain, Math.Max(tolerance, row.Tolerance));
            var plane = archived is ProceduralBlendSurface3d or BallPatchSurface3d
                ? null : SurfaceParameterCurves.TryReadAffinePatch(surface);
            var reversed = firstUse[i] ?? throw Invalid("A face has no use in a shell.");
            var range = Block(row.FirstLoop, row.LoopCount, loops.Length, "face loops");
            var ids = new BrepLoopId[range.Length];
            for (var j = 0; j < ids.Length; j++)
            {
                var index = range.Start + j;
                ids[j] = new(index);
                if (loops[index] is not null)
                    throw Invalid("A loop belongs to more than one face.");
                loops[index] = BuildLoop(data, data.Loops[index], i, j, index, edges, uses, keptTrims,
                    surface, plane, domain, tolerance);
            }
            faces[i] = plane is not null ? new(plane, domain, ids, reversed)
                : new(surface, ids, reversed, modeledDomain: domain,
                    surfaceLabel: ReadSurfaceLabel(archived, domain, retainStoredTypedGeometry));
            if (archived is ProceduralBlendSurface3d blend)
                faces[i] = faces[i].WithProceduralBlend(blend.Definition, blend.FormDeviationBound, blend.ParameterMap,
                    blend.HasSectionContinuation);
            // Native construction floors the row at the file body zone. Ordinary managed faces use zero
            // at that floor, and the managed body retains its existing half-width calibration.
            if (row.Tolerance > tolerance)
                faces[i] = faces[i].WithTolerance(row.Tolerance);
            if (retainStoredTypedGeometry && plane is null && (archived is LegacyExtrusionSurface or
                LegacyRevolutionSurface { Kind: LegacyRevolutionKind.Revolution, GeneratorSplineMetadata: not null } ||
                (faces[i].SurfaceLabel is (ConeFaceLabel or CylinderFaceLabel or SphereFaceLabel or TorusFaceLabel) &&
                 archived is LegacyRevolutionSurface
                     { Kind: LegacyRevolutionKind.Cone or LegacyRevolutionKind.Cylinder or LegacyRevolutionKind.Sphere or LegacyRevolutionKind.Torus })))
                StoredFaceSurfaces.Add(faces[i], archived);
        }
        if (loops.Any(loop => loop is null))
            throw Invalid("A loop has no owning face.");

        var radial = BuildRadial(data, uses);
        var body = new Brep(vertices, edges, loops, faces, shells, regions, radial, tolerance: tolerance * .5)
            .ReanchorAuthoredRadialUses(default);
        var issues = body.CheckTopology();
        if (issues.Length != 0)
            throw Invalid($"The reconstructed topology is invalid ({issues[0]}).");
        if (CoverKeptTrims(body, uses, keptTrims, out var raisedEdges, out var raisedVertices))
            body = new Brep(raisedVertices, raisedEdges, loops, faces, shells, regions, radial, tolerance: tolerance * .5)
                .ReanchorAuthoredRadialUses(default);
        if (storedConics is not null)
            StoredSpatialConics.Add(body, storedConics);
        return body;

        BrepVertexId? ReadVertex(ulong id) => id is NoObject or UndefinedReference ? null
            : new BrepVertexId(Index(id, vertices.Length, "edge vertex"));
    }

    private static double ReadBodyZone(Tables data)
    {
        if (data.Tolerance > 0)
            return data.Tolerance;
        var extent = data.Vertices.Length == 0 ? 1d : 0d;
        foreach (var row in data.Vertices)
            extent = Math.Max(extent, row.Point.OffsetFrom(default).MaximumMagnitude);
        return extent * 1e-5;
    }

    private static (BrepShell[] Shells, BrepRegion[] Regions) BuildShells(Tables data, List<BrepEdgeId>?[] wires)
    {
        if (data.Regions.Length == 0 && data.Shells.Length == 0)
            return ([], [new(true, [])]);

        var shells = new BrepShell[data.Shells.Length];
        if (data.IsManifold && data.Regions.Length == 1 && shells.Length != 0)
        {
            // A single serialized material region has one face-use list per boundary.
            // Every list supplies both physical sides.
            var inside = new BrepShell[shells.Length * 2];
            var implied = new BrepRegion[shells.Length + 1];
            var material = new BrepShellId[shells.Length];
            implied[0] = new(true, [new(0)]);
            implied[1] = new(false, material);
            for (var i = 0; i < shells.Length; i++)
            {
                var row = data.Shells[i];
                if (row.Kind != 0)
                    throw Invalid("An implicit material region requires face shells.");
                var opposite = i == 0 ? 0 : i + 1;
                inside[i * 2] = new(new(opposite), BuildFaceUses(row, false));
                inside[i * 2 + 1] = new(new(1), BuildFaceUses(row, true));
                material[i] = new(i * 2 + 1);
                if (i != 0)
                    implied[opposite] = new(false, [new(i * 2)], isVoid: true);
            }
            return (inside, implied);
        }

        var regions = new BrepRegion[data.Regions.Length];
        for (var i = 0; i < regions.Length; i++)
        {
            var row = data.Regions[i];
            var range = Block(row.First, row.Count, shells.Length, "region shells");
            var ids = new BrepShellId[range.Length];
            for (var j = 0; j < ids.Length; j++)
            {
                var index = range.Start + j;
                if (shells[index] is not null)
                    throw Invalid("A shell belongs to more than one region.");
                ids[j] = new(index);
                var shell = data.Shells[index];
                shells[index] = shell.Kind switch
                {
                    0 => new(new(i), BuildFaceUses(shell, false)),
                    1 => new(new(i), [], ReadWireEdges(index, shell.First)),
                    _ => new(new(i), [], null, new BrepVertexId(Index(shell.First, data.Vertices.Length, "shell vertex"))),
                };
            }
            regions[i] = new(i == 0, ids, row.IsVoid);
        }
        if (shells.Any(shell => shell is null))
            throw Invalid("A shell has no owning region.");
        return (shells, regions);

        BrepEdgeId[] ReadWireEdges(int shell, ulong first)
        {
            BrepEdgeId id = new(Index(first, data.Edges.Length, "first wire edge"));
            if (wires[shell] is not { } list || !list.Remove(id))
                throw Invalid("The first wire edge does not belong to its shell.");
            return [id, .. list];
        }

        BrepFaceUse[] BuildFaceUses(ShellRow shell, bool opposite)
        {
            var range = Block(shell.First, shell.Count, data.FaceUses.Length, "shell face uses");
            var result = new BrepFaceUse[range.Length];
            for (var i = 0; i < result.Length; i++)
            {
                var faceUse = data.FaceUses[range.Start + i];
                result[i] = new(new(Index(faceUse.Face, data.Faces.Length, "face use")), !faceUse.Same ^ opposite);
            }
            return result;
        }
    }

    private static BrepLoop BuildLoop(Tables data, LoopRow row, int face, int faceLoop, int loop,
        BrepEdge[] edges, BrepEdgeUseReference?[] occurrences, bool[] keptTrims, BSplineSurface surface, PlanarSurface3d? plane,
        Bounds2d domain, double tolerance)
    {
        if (row.Kind == 1)
            return new([], new BrepVertexId(Index(row.First, data.Vertices.Length, "point loop vertex")));

        var range = Block(row.First, row.Count, data.EdgeUses.Length, "loop edge uses");
        var trims = new BrepTrim[range.Length];
        for (var i = 0; i < trims.Length; i++)
        {
            var index = range.Start + i;
            var use = data.EdgeUses[index];
            if (use.Owner != (ulong)loop || use.Kind == 2)
                throw Invalid("A face edge use has the wrong loop owner.");
            var uv = use.Uv < NoUvCurve ? At(data.UvCurves, use.Uv, "loop UV curve") : null;
            if (use.Kind != 0)
            {
                if (uv is null)
                    throw new NotSupportedException("A collapsed legacy edge use has no stored UV curve.");
                trims[i] = new(null, new(Index(use.Entity, data.Vertices.Length, "pole vertex")), !use.Same, uv);
                continue;
            }
            if (occurrences[index] is not null)
                throw Invalid("An edge use belongs to more than one face occurrence.");
            BrepEdgeId edgeId = new(Index(use.Entity, edges.Length, "loop edge"));
            var edge = edges[edgeId.Index];
            var support = (ISurface3d?)plane ?? surface;
            var faceZone = Math.Max(tolerance, data.Faces[face].Tolerance);
            if (uv is null || !TrimEndsFit(data, edge, uv, support, faceZone, tolerance))
            {
                var recover = Math.Clamp(tolerance, 1e-9, SurfaceParameterCurves.MaximumTolerance);
                var boundary = new SurfaceBoundaryEdge(edge.Curve, edge.Interval);
                if (SurfaceParameterCurves.TryRecoverExact(support, boundary, out var recovered, recover, domain) &&
                    recovered is ICurve3d embedded)
                    uv = embedded;
                else if (TryFitArchivedUv(surface, boundary, domain, recover) is { } fitted)
                    uv = fitted;
                else
                {
                    var state = uv is null ? "missing" : "inconsistent";
                    throw new NotSupportedException($"The {state} UV curve on legacy face {face}, loop {faceLoop}, edge {edgeId.Index} ({edge.Curve.GetType().Name}) could not be recovered.");
                }
            }
            else
                keptTrims[index] = true;

            trims[i] = new(edgeId, null, !use.Same, uv);
            occurrences[index] = new(new(face), faceLoop, i, !use.Same);
        }
        return new(trims);
    }

    private static ICurve3d? TryFitArchivedUv(BSplineSurface surface, SurfaceBoundaryEdge edge, Bounds2d domain, double reach)
    {
        ICurve3d? spatial = edge.Curve switch
        {
            BSplineCurve or HomogeneousBSplineCurve => edge.Curve,
            LineSegment3d line => line.ToBSplineCurve(),
            _ => null,
        };
        if (spatial is null || !SurfaceParameterCurves.TryFit(surface, edge, out var fitted, reach, domain) ||
            fitted is not BSplineCurve2d spline)
            return null;
        var controls = spline.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
            controls[i] = domain.Clamp(controls[i]);
        var parameters = new BSplineCurve2d(spline.Degree, controls, spline.Knots);
        var resolution = reach / 4;
        if (spatial.TryBoundLiftGap(parameters, surface, out var bound, edge.Interval, resolution, reach) && bound <= reach)
            return parameters;
        if (spatial is not BSplineCurve splineEdge)
            return null;
        ICurve3d proofCurve = parameters;
        var first = controls[0];
        var last = controls[^1];
        if ((first.X == last.X || first.Y == last.Y) && first != last)
        {
            var segment = new Bounds2d(first, last);
            // A continuous curve contained in this segment and reaching both ends has the segment's image.
            if (controls.All(point => segment.Contains(point)))
                proofCurve = new BSplineCurve2d(1, [first, last],
                    [edge.Interval.Min, edge.Interval.Min, edge.Interval.Max, edge.Interval.Max]);
        }
        return splineEdge.TryBoundTrimImageGap(proofCurve, surface, out bound, edge.Interval, edge.Interval,
            surface.ActiveSurfaceBounds, resolution, reach) && bound <= reach ? parameters : null;
    }

    private static bool TrimEndsFit(Tables data, BrepEdge edge, ICurve3d uv, ISurface3d support,
        double faceZone, double bodyZone)
    {
        return Fits(uv.DomainStart, edge.Interval.Min, edge.StartVertex, SplineKnotSide.Right) &&
            Fits(uv.DomainEnd, edge.Interval.Max, edge.EndVertex, SplineKnotSide.Left);

        bool Fits(double trimParameter, double edgeParameter, BrepVertexId? endpoint, SplineKnotSide side)
        {
            try
            {
                var uvPoint = uv.Evaluate(trimParameter, side);
                var lifted = support.Evaluate(uvPoint.X, uvPoint.Y);
                var spatial = edge.Curve.Evaluate(edgeParameter, side);
                if (!(lifted.OffsetFrom(spatial).Length <= faceZone + edge.Tolerance))
                    return false;
                if (endpoint is not { } id)
                    return true;
                var vertex = data.Vertices[id.Index];
                return lifted.OffsetFrom(vertex.Point).Length <= faceZone + Math.Max(bodyZone, vertex.Tolerance);
            }
            catch (Exception error) when (error is ArgumentOutOfRangeException or ArithmeticException)
            {
                return false;
            }
        }
    }

    private static bool CoverKeptTrims(Brep body, BrepEdgeUseReference?[] uses, bool[] kept,
        out BrepEdge[] edges, out BrepVertex[] vertices)
    {
        var roundoff = double.BitIncrement(1d) - 1d;
        var raises = new Dictionary<BrepEdgeId, double>();
        for (var i = 0; i < uses.Length; i++)
        {
            if (!kept[i] || uses[i] is not { } use)
                continue;
            var loop = body.GetFace(use.Face).Loops[use.LoopIndex];
            var edge = body.GetLoop(loop).GetTrim(use.TrimIndex).Edge!.Value;
            var zone = body.GetEdge(edge).Tolerance;
            if (!body.TryBoundEdgeTrimImageGap(use.Face, loop, use.TrimIndex, out var bound, zone / 100,
                    zone / (1 + 8 * roundoff)))
                continue;
            bound *= 1 + 4 * roundoff;
            if (double.IsFinite(bound) && bound > zone)
                raises[edge] = Math.Max(bound, raises.GetValueOrDefault(edge));
        }

        if (raises.Count == 0)
        {
            edges = [];
            vertices = [];
            return false;
        }
        edges = body.Edges.ToArray();
        vertices = body.Vertices.ToArray();
        foreach (var (id, bound) in raises)
        {
            var edge = edges[id.Index];
            edges[id.Index] = edge with { Tolerance = bound };
            if (edge.StartVertex is { } start)
                vertices[start.Index] = vertices[start.Index] with { Tolerance = Math.Max(bound, vertices[start.Index].Tolerance) };
            if (edge.EndVertex is { } end)
                vertices[end.Index] = vertices[end.Index] with { Tolerance = Math.Max(bound, vertices[end.Index].Tolerance) };
        }
        return true;
    }

    private static BrepEdgeUseReference[]?[] BuildRadial(Tables data, BrepEdgeUseReference?[] occurrences)
    {
        var byEdge = new int[data.Edges.Length];
        for (var i = 0; i < occurrences.Length; i++)
            if (occurrences[i] is not null)
                byEdge[Index(data.EdgeUses[i].Entity, byEdge.Length, "radial edge")]++;

        var result = new BrepEdgeUseReference[]?[data.Edges.Length];
        for (var i = 0; i < result.Length; i++)
        {
            if (byEdge[i] == 0)
                continue;
            var primary = DecodeUse(data.Edges[i].Primary, occurrences.Length);
            var current = primary;
            var radial = new BrepEdgeUseReference[byEdge[i]];
            for (var j = 0; j < radial.Length; j++)
            {
                var row = data.EdgeUses[current];
                if (row.Entity != (ulong)i || occurrences[current] is not { } occurrence || j != 0 && current == primary)
                    throw Invalid("The radial links do not visit every occurrence of their edge.");
                radial[j] = occurrence;
                var next = DecodeUse(row.Next, occurrences.Length);
                current = next == current ? DecodeUse(row.MateNext, occurrences.Length) : next;
            }
            if (current != primary)
                throw Invalid("A radial cycle fails to close at its primary occurrence.");
            result[i] = radial;
        }
        return result;
    }

    private static BSplineSurface ReadFaceSpline(ISurface3d archived, Bounds2d domain, double zone)
    {
        if (archived is LegacyOffsetSurface offset)
        {
            var basis = ReadFaceSpline(offset.ExtendedBasis ?? offset.Basis, domain, zone);
            if (offset.Distance == 0)
                return basis;
            if (SurfaceParameterCurves.TryReadAffinePatch(basis, relativeTolerance: 0) is { } plane)
            {
                // Use an in-domain point for a stored chart whose origin lies outside its bounded spline.
                var start = offset.Evaluate(domain.Min.X, domain.Min.Y);
                var origin = start.Along(plane.AxisU, -domain.Min.X).Along(plane.AxisV, -domain.Min.Y);
                return new PlanarSurface3d(origin, plane.AxisU, plane.AxisV).CreatePatch(domain);
            }
            if (offset.Basis is not LegacyOffsetSurface &&
                basis.ActiveSurfaceBounds.Contains(domain.Min) && basis.ActiveSurfaceBounds.Contains(domain.Max) &&
                zone / 16 > 0 && basis.TryFitNormalOffsetOnDomain(offset.Distance, zone / 16, domain, out var fit, out _))
                return fit;
            throw new NotSupportedException("The archived offset face has no certified spline chart in its modeled domain.");
        }
        var form = archived switch
        {
            LegacyPlanarSurface plane => plane.StoredSpline,
            LegacyRevolutionSurface revolution => revolution.StoredSpline,
            LegacyExtrusionSurface extrusion => extrusion.StoredSpline,
            ProceduralBlendSurface3d blend => blend.NurbsForm,
            BallPatchSurface3d ball => ball.Spline,
            _ => archived,
        };
        if (form is LegacyUnclampedSurface stored)
            form = stored.Spline;
        return form as BSplineSurface ?? throw new NotSupportedException("The legacy face has no supported B-spline form.");
    }

    private static IBrepFaceLabel? ReadSurfaceLabel(ISurface3d surface, Bounds2d modeledDomain, bool retainStoredTypedGeometry) => surface switch
    {
        BallPatchSurface3d ball => ball.Label,
        LegacyRevolutionSurface revolution => revolution.Kind switch
        {
            LegacyRevolutionKind.Cylinder => new CylinderFaceLabel(revolution.Frame, revolution.Radius),
            LegacyRevolutionKind.Cone when revolution.SemiAngleDegrees is { } angle =>
                new ConeFaceLabel(revolution.Frame, revolution.Radius, angle * (Math.PI / 180)),
            LegacyRevolutionKind.Sphere => new SphereFaceLabel(revolution.Frame, revolution.Radius),
            LegacyRevolutionKind.Torus when retainStoredTypedGeometry => ReadCertifiedRingTorusLabel(revolution, modeledDomain),
            _ => null,
        },
        _ => null,
    };

    private static TorusFaceLabel? ReadCertifiedRingTorusLabel(LegacyRevolutionSurface revolution, Bounds2d modeledDomain)
    {
        var major = revolution.Radius;
        var minor = revolution.RadialParameter;
        if (!(minor > 0 && major > minor && double.IsFinite(major)) ||
            revolution.StoredSpline is not BSplineSurface
                { DegreeU: 2, DegreeV: 2, ControlPointCountU: <= 9, ControlPointCountV: <= 9 } spline ||
            !spline.ActiveSurfaceBounds.TryIntersect(modeledDomain, out var active))
            return null;

        var u = active.U.Midpoint;
        var v = active.V.Midpoint;
        if (!(active.U.Min < u && u < active.U.Max && active.V.Min < v && v < active.V.Max))
            return null;
        try
        {
            // The implicit equation also admits curves and points on the support.
            var (point, du, dv) = spline.EvaluateWithDerivatives(u, v);
            if (!point.IsFinite || !du.TryNormalizeDirection(out var tangentU) || !dv.TryNormalizeDirection(out var tangentV) ||
                !(tangentU.Cross(tangentV).Length > CertifiedGeometry.Gamma(32)))
                return null;
        }
        catch (ArithmeticException)
        {
            return null;
        }

        // Legacy torus STEP V is the absolute tube angle. The face's modeled chart stays on the stored spline.
        var support = new TorusSurface3d(revolution.Frame, major, minor);
        return spline.LiesOnAnalyticSupport(support)
            ? new(support.Frame, support.MajorRadius, support.MinorRadius, support.TubeStartRadians)
            : null;
    }

    private static (int Start, int Length) Block(ulong first, ulong count, int length, string name)
    {
        if (count == 0)
            return (0, 0);
        if (first >= (ulong)length || count > (ulong)length - first)
            throw Invalid($"The {name} block lies outside its table.");
        return ((int)first, (int)count);
    }

    private static int DecodeUse(long value, int length) =>
        Index((ulong)(value < 0 ? ~value : value), length, "signed edge use");

    private static T At<T>(T[] rows, ulong id, string name) => rows[Index(id, rows.Length, name)];

    private static int Index(ulong id, int length, string name) => id < (ulong)length
        ? (int)id : throw Invalid($"The {name} index lies outside its table.");

    private static InvalidDataException Invalid(string reason) => new($"Legacy B-rep. {reason}");
}
