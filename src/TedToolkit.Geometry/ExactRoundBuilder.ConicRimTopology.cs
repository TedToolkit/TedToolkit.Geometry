// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rail replacement and local stitch in SolidCore's blend/fillet_executive/session/insertion.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryAssembleConicRim(Brep body, ConicRim rim, double tolerance, BrepBlendFaceLog? log,
        BrepBlendFaceKind kind, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var vertices = body.Vertices.ToArray().ToList();
        var edges = body.Edges.ToArray().ToList();
        var loops = body.Loops.ToArray().ToList();
        var faces = body.Faces.ToArray().ToList();
        var corners = new Dictionary<BrepVertexId, (BrepVertexId Second, BrepEdgeId Section)>();
        var rails = new Dictionary<BrepEdgeId, BrepEdgeId>();
        var tol = Math.Min(tolerance, body.Tolerance);
        if (!(tol > 0))
            return false;

        var made = log is null ? null : ImmutableArray.CreateBuilder<BrepMadeBlendFace>(rim.Segments.Length);
        foreach (var segment in rim.Segments)
        {
            var form = segment.Surface;
            var (u0, u1) = form.DomainU;
            var (v0, v1) = form.DomainV;
            if (!TryCorner(segment.Start, form.CreateIsoCurveAtU(u0), out var start) ||
                !TryCorner(segment.End, form.CreateIsoCurveAtU(u1), out var end))
                return false;
            var firstRail = segment.Edge;
            edges[firstRail.Index] = SplineEdge(form.CreateIsoCurveAtV(v0), segment.Start, segment.End);
            var secondRail = AppendEdge(SplineEdge(form.CreateIsoCurveAtV(v1), start.Second, end.Second));
            rails.Add(firstRail, secondRail);
            var roundLoop = new BrepLoopId(loops.Count);
            loops.Add(new(new BrepEdgeUse[]
            {
                Use(firstRail, new(u0, v0, 0), new(u1, v0, 0), false),
                Use(end.Section, new(u1, v0, 0), new(u1, v1, 0), false),
                Use(secondRail, new(u0, v1, 0), new(u1, v1, 0), true),
                Use(start.Section, new(u0, v0, 0), new(u0, v1, 0), true),
            }));
            made?.Add(new(new(faces.Count), kind));
            faces.Add(new(form, [roundLoop], false, surfaceLabel: segment.Label));
        }

        var seams = new Dictionary<BrepEdgeId, (double Start, double End)>();
        foreach (var (id, owner) in rim.Seams)
        {
            var original = body.GetEdge(id);
            var first = original.StartVertex!.Value;
            var last = original.EndVertex!.Value;
            var from = owner == rim.Second && corners.TryGetValue(first, out var start) ? start.Second : first;
            var to = owner == rim.Second && corners.TryGetValue(last, out var end) ? end.Second : last;
            var a = vertices[from.Index].Point;
            var b = vertices[to.Index].Point;
            if (!TryContinueConicRimSeam(body, id, a, b, tol, out var interval))
                return false;
            edges[id.Index] = original with { Curve = new LineSegment3d(a, b),
                Interval = new(0, 1), StartVertex = from, EndVertex = to, CurveLabel = null };
            seams.Add(id, interval);
        }

        if (!RewriteSupport(rim.First, secondSide: false) || !RewriteSupport(rim.Second, secondSide: true) ||
            !TryAttachConicRimFaces(body, rim, faces, out var shells))
            return false;
        var candidate = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells,
            body.Regions.ToArray(), tolerance: body.Tolerance);
        if (!candidate.IsManifoldSolid || candidate.CheckTopology().Length != 0)
            return false;
        var moved = new HashSet<BrepVertexId>(corners.Keys);
        foreach (var corner in corners.Values)
            moved.Add(corner.Second);
        if (!TryReconcileRoundVertices(candidate, moved, tol, out rounded))
            return false;
        log?.Commit(made!.MoveToImmutable());
        return true;

        bool TryCorner(BrepVertexId vertex, BSplineCurve section, out (BrepVertexId Second, BrepEdgeId Section) corner)
        {
            if (corners.TryGetValue(vertex, out corner))
            {
                var previous = edges[corner.Section.Index].Curve;
                foreach (var fraction in RingSamples)
                    if (AtFraction(previous, fraction).OffsetFrom(AtFraction(section, fraction)).Length > tol)
                        return false;
                return true;
            }
            vertices[vertex.Index] = new(section.ControlPoints[0]);
            var other = new BrepVertexId(vertices.Count);
            vertices.Add(new(section.ControlPoints[^1]));
            corner = (other, AppendEdge(SplineEdge(section, vertex, other)));
            corners.Add(vertex, corner);
            return true;
        }

        bool RewriteSupport(BrepFaceId faceId, bool secondSide)
        {
            var face = body.GetFace(faceId);
            foreach (var loopId in face.Loops)
            {
                var original = body.GetLoop(loopId);
                var trims = new BrepTrim[original.TrimCount];
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = original.GetTrim(i);
                    if (trim.Edge is { } id && rails.TryGetValue(id, out var secondRail))
                    {
                        var rail = secondSide ? secondRail : id;
                        if (!TryMakeRoundRailTrim(face, edges[rail.Index], trim.ParameterCurve, tol, out var uv))
                            return false;
                        foreach (var fraction in RingSamples[1..^1])
                        {
                            var point = AtFraction(uv, fraction);
                            if (body.ClassifyFaceUv(faceId, new(point.X, point.Y), tol).Location == BrepFacePointLocation.Outside)
                                return false;
                        }
                        trim = trim with { Edge = rail, ParameterCurve = uv };
                    }
                    else if (trim.Edge is { } seam && seams.TryGetValue(seam, out var extent))
                    {
                        var old = trim.ParameterCurve;
                        var a = old.Evaluate(old.DomainStart);
                        var b = old.Evaluate(old.DomainEnd, SplineKnotSide.Left);
                        var delta = b.OffsetFrom(a);
                        var uv = new LineSegment3d(a.Along(delta, extent.Start), a.Along(delta, extent.End));
                        if (!LiftMatches(face.Surface, uv, edges[seam.Index], tol))
                            return false;
                        trim = trim with { ParameterCurve = uv };
                    }
                    else if (trim.SingularVertex is { } pole && corners.ContainsKey(pole))
                        return false;
                    trims[i] = trim;
                }
                loops[loopId.Index] = new(trims, original.Vertex);
            }
            return true;
        }

        BrepEdgeId AppendEdge(BrepEdge edge)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(edge);
            return id;
        }

        BrepEdgeUse Use(BrepEdgeId id, Point3d from, Point3d to, bool reversed) =>
            new(id, reversed, new LineSegment3d(from, to).ToBSplineCurve().Reparameterize(edges[id.Index].Interval));

        static BrepEdge SplineEdge(BSplineCurve curve, BrepVertexId start, BrepVertexId end) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), start, end);
    }

    private static bool TryReconcileRoundVertices(Brep candidate, HashSet<BrepVertexId> moved, double tolerance,
        [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var vertices = candidate.Vertices.ToArray();
        for (var i = 0; i < candidate.Edges.Length; i++)
        {
            var edge = candidate.Edges[i];
            var start = edge.StartVertex is { } first && moved.Contains(first);
            var end = edge.EndVertex is { } last && moved.Contains(last);
            if (!start && !end)
                continue;
            foreach (var use in candidate.GetRadialEdgeUses(new(i)))
            {
                var face = candidate.GetFace(use.Face);
                var reversed = candidate.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex).IsReversed;
                if (start && !Accommodate(use, reversed) || end && !Accommodate(use, !reversed))
                    return false;
            }
        }

        rounded = new Brep(vertices, candidate.Edges.ToArray(), candidate.Loops.ToArray(), candidate.Faces.ToArray(),
            candidate.Shells.ToArray(), candidate.Regions.ToArray(), tolerance: candidate.Tolerance);
        return true;

        bool Accommodate(BrepEdgeUseReference use, bool atEnd)
        {
            if (candidate.GetEdgeUseVertexGap(use, atEnd) is not { FaceFoot: { } foot } gap)
                return false;
            // Adjacent exact sections are formed independently. Enclose measured endpoint and support roundoff.
            var distance = Math.Max(gap.EdgeDistance, foot.Distance);
            if (!(distance <= tolerance / 2))
                return false;
            var vertex = vertices[gap.Vertex.Index];
            if (distance > vertex.Tolerance / 2)
                vertices[gap.Vertex.Index] = vertex with { Tolerance = Math.BitIncrement(2 * distance) };
            return true;
        }
    }

    private static bool TryContinueConicRimSeam(Brep body, BrepEdgeId seam, Point3d start, Point3d end, double tolerance,
        out (double Start, double End) extent)
    {
        extent = default;
        var old = body.GetEdge(seam);
        var a = old.Curve.Evaluate(old.Interval.Min);
        var b = old.Curve.Evaluate(old.Interval.Max, SplineKnotSide.Left);
        var direction = b.OffsetFrom(a);
        var length = direction.Length;
        if (!direction.TryNormalizeDirection(out var unit))
            return false;
        foreach (var fraction in RingSamples)
            if (old.Curve.Evaluate(old.Interval.Evaluate(fraction)).OffsetFrom(a.Along(direction, fraction)).Length > tolerance)
                return false;
        var p = start.OffsetFrom(a);
        var q = end.OffsetFrom(a);
        var first = p.Dot(unit);
        var last = q.Dot(unit);
        if (last - first <= tolerance || p.Subtract(unit.Scale(first)).Length > tolerance || q.Subtract(unit.Scale(last)).Length > tolerance)
            return false;
        extent = (first / length, last / length);
        return true;
    }

    private static bool TryMakeRoundRailTrim(BrepFace face, BrepEdge rail, ICurve3d original, double tolerance,
        [NotNullWhen(true)] out ICurve3d? trim)
    {
        trim = null;
        var domain = face.Surface.ActiveSurfaceBounds;
        var support = (ISurface3d?)face.Plane ?? face.Surface;
        if (!SurfaceParameterCurves.TryRecoverFittedEdge(support, new(rail.Curve, rail.Interval, false), out var uv, tolerance / 16, domain))
            return false;
        if (face.Plane is not null)
        {
            trim = (ICurve3d)uv;
            return LiftMatches(face.Surface, trim, rail, tolerance);
        }

        var closed = SplineClosure.GetClosedAxes(face.Surface);
        var fit = BrepCurveGeometry.ToBoundedSpline((ICurve3d)uv, rail.Interval, 0);
        var reference = AtFraction(original, .5);
        var middle = AtFraction(fit, .5);
        var shiftU = closed.U ? Math.Round((reference.X - middle.X) / domain.Width) * domain.Width : 0;
        var shiftV = closed.V ? Math.Round((reference.Y - middle.Y) / domain.Height) * domain.Height : 0;
        var controls = fit.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var point = controls[i];
            var x = point.X + shiftU;
            var y = point.Y + shiftV;
            var clamped = domain.Clamp(new Point2d(x, y));
            if (Math.Abs(x - clamped.X) > domain.Width * 1e-9 || Math.Abs(y - clamped.Y) > domain.Height * 1e-9)
                return false;
            controls[i] = new(clamped.X, clamped.Y, 0);
        }
        var candidate = new BSplineCurve(fit.Degree, controls, fit.Knots, fit.Weights);
        if (!LiftMatches(face.Surface, candidate, rail, tolerance))
            return false;
        trim = candidate;
        return true;
    }

    private static bool TryAttachConicRimFaces(Brep body, ConicRim rim, List<BrepFace> faces, out BrepShell[] shells)
    {
        shells = body.Shells.ToArray();
        var materialCount = 0;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var sides = shell.Faces.ToArray();
            var first = Array.FindIndex(sides, side => side.Face == rim.First);
            var second = Array.FindIndex(sides, side => side.Face == rim.Second);
            if (first < 0 && second < 0)
                continue;
            if (first < 0 || second < 0)
                return false;
            var material = !body.GetRegion(shell.Region).IsVoid;
            if (material)
                materialCount++;
            var additions = new BrepFaceUse[rim.Segments.Length];
            for (var j = 0; j < additions.Length; j++)
            {
                var segment = rim.Segments[j];
                var id = new BrepFaceId(body.Faces.Length + j);
                var reversed = !(sides[first].IsReversed ^ segment.FirstSideIsReversed);
                additions[j] = new(id, reversed);
                if (material)
                    faces[id.Index] = faces[id.Index].WithLoops(faces[id.Index].Loops.ToArray(), reversed);
            }
            shells[i] = new(shell.Region, [.. sides, .. additions], shell.WireEdges.ToArray(), shell.Vertex);
        }
        return materialCount == 1;
    }
}
