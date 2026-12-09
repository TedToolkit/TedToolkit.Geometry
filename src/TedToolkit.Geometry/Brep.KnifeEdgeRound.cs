// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the full-height knife-edge rolling-ball section recorded in SolidCore's #851 gallery case.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep? TryRoundAxialKnifeEdge(BrepEdgeId edge, double radius, double tolerance,
        CancellationToken cancellationToken, out BrepFaceId roundFace)
    {
        roundFace = default;
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (6, 12, 8, 6) ||
            !IsManifoldSolid || GetMaterialCensus() != (1, 0))
            return null;

        var vertexZone = _vertices[0].Tolerance;
        var edgeZone = _edges[0].Tolerance;
        if (vertexZone != 0 && vertexZone != Tolerance || edgeZone != 0 && edgeZone != Tolerance ||
            _vertices.Any(vertex => vertex.Tolerance != vertexZone || vertex.MassAttribute.HasValue) ||
            _edges.Any(item => item.Tolerance != edgeZone || item.MassAttribute.HasValue || item.RayTraversalIsReversed ||
                item.CurveLabel is not (null or Circle3d)) || _faces.Any(face => face.Loops.Length != 1 || face.Tolerance != 0 ||
                face.MassAttribute.HasValue || face.SurfaceLabel is not (null or CylinderFaceLabel) || face.OffsetDefinition is not null ||
                face.ScrewSweepDefinition is not null || face.ProceduralSweep is not null || face.ProceduralBlend is not null ||
                face.DraftedSurface is not null))
            return null;

        cancellationToken.ThrowIfCancellationRequested();
        if (!TryReadKnifeChamferSite(edge, tolerance, out var site) ||
            _faces[site.Cylinder.Index].SurfaceLabel is not CylinderFaceLabel originalCylinder ||
            _faces.Count(face => face.SurfaceLabel is CylinderFaceLabel) != 1 ||
            !TryReadKnifeChamferPrism(site, tolerance, out var prism, out var limit) || !(radius < limit.EmptyAtDistance))
            return null;

        var extent = _vertices.Max(vertex => Math.Max(vertex.Point.MaximumMagnitude,
            vertex.Point.OffsetFrom(site.Frame.Origin).MaximumMagnitude));
        var precision = CertifiedGeometry.Gamma(512) * extent;
        var proof = 16 * precision;
        if (!(precision > 0 && proof <= tolerance && radius > proof && site.Radius - radius > proof) ||
            !IsTightKnifeRoundProfile(prism.Region.Outer, site.Radius, proof) ||
            !TryReadKnifeCapCircles(site.Cylinder, prism, out var lower, out var upper))
            return null;

        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            var held = _edges[i];
            // The two proved circular cap rims are trimmed and get new guides. The archived cylindrical guides
            // approximate their spatial clock within the authored edge zone even on the exact held cylinder.
            var replacedRim = id == lower.Edge && lower.Label is not null || id == upper.Edge && upper.Label is not null;
            var trimLimit = replacedRim ? Math.Max(proof, .5 * Math.Min(Tolerance, held.Tolerance)) : proof;
            if (held.StartVertex is not { } start || held.EndVertex is not { } end ||
                !(held.Curve.Evaluate(held.Interval.Min, SplineKnotSide.Right).OffsetFrom(_vertices[start.Index].Point).Length <= proof) ||
                !(held.Curve.Evaluate(held.Interval.Max, SplineKnotSide.Left).OffsetFrom(_vertices[end.Index].Point).Length <= proof) ||
                !TryBoundEdgeTrimGap(id, trimLimit, out _, cancellationToken))
                return null;
        }
        if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            site.ReadChord(radius) is not { } chord || !TryRoundKnifeProfile(prism.Region.Outer, chord, radius, proof, out var rounded))
            return null;

        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            var result = BrepPrimitives.CreateProfilePrism(new(rounded), site.Frame, prism.Lower, prism.Upper,
                joinTolerance: tolerance, zoneTolerance: tolerance).WithTolerance(Tolerance);
            if ((result.Faces.Length, result.Edges.Length, result.Vertices.Length) != (7, 15, 10))
                return null;
            var center = site.Frame.ToWorld(new Point3d(chord.Plane.X, radius, prism.Lower));
            if (!Frame3d.TryReadOrthonormalAxes(center, site.Frame.XAxis, site.Frame.YAxis, out var roundFrame))
                return null;
            var newCylinder = new CylinderFaceLabel(roundFrame, radius);
            if (!result.TryFindKnifeRoundWall(originalCylinder, out var keptWall) ||
                !result.TryFindKnifeRoundWall(newCylinder, out var made) || made == keptWall ||
                !result.AttachKnifeCapCircles(keptWall, site.Frame, prism, lower.Label, upper.Label, proof))
                return null;
            result._faces[keptWall.Index] = result._faces[keptWall.Index].WithSurfaceLabel(originalCylinder);
            result._faces[made.Index] = result._faces[made.Index].WithSurfaceLabel(newCylinder);
            for (var i = 0; i < result._vertices.Length; i++)
                result._vertices[i] = result._vertices[i] with { Tolerance = vertexZone };
            for (var i = 0; i < result._edges.Length; i++)
                result._edges[i] = result._edges[i] with { Tolerance = edgeZone };

            // The two cap curves can retain their original label sense by reversing their spatial and UV clocks together.
            // Construct a fresh topology reader after that edit, before checking its radial order and material orientation.
            var candidate = new Brep(result._vertices, result._edges, result._loops, result._faces, result._shells, result._regions, Tolerance);
            if (!candidate.IsManifoldSolid || candidate.GetMaterialCensus() != (1, 0) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;
            roundFace = made;
            return candidate;
        }
        catch (Exception error) when (IsPrismRefusal(error) || error is InvalidOperationException)
        {
            return null;
        }
    }

    private static bool IsTightKnifeRoundProfile(PlanarProfileLoop outer, double radius, double proof)
    {
        if (outer.Segments.Length != 4 || outer.Segments.Count(segment => segment is ProfileLine) != 3 ||
            outer.Segments.Single(segment => segment is not ProfileLine) is not ProfileArc arc ||
            Math.Abs(arc.Radius - radius) > proof || arc.Center.DistanceTo(new(0, radius)) > proof ||
            Math.Abs(Math.Abs(arc.SweepRadians) - Math.PI / 2) * radius > proof)
            return false;

        var width = outer.Segments.Max(segment => segment.Start.X);
        if (!(width - radius > proof))
            return false;
        Point2d[] corners = [default, new(width, 0), new(width, radius), new(radius, radius)];
        var unmatched = new HashSet<int>(Enumerable.Range(0, corners.Length));
        foreach (var segment in outer.Segments)
        {
            var site = Array.FindIndex(corners, point => segment.Start.DistanceTo(point) <= proof);
            if (!unmatched.Remove(site))
                return false;
        }

        return arc.Start.DistanceTo(corners[3]) <= proof && arc.End.DistanceTo(corners[0]) <= proof ||
            arc.End.DistanceTo(corners[3]) <= proof && arc.Start.DistanceTo(corners[0]) <= proof;
    }

    private bool TryReadKnifeCapCircles(BrepFaceId wall, PrismGeometry prism, out (BrepEdgeId Edge, Circle3d? Label) lower,
        out (BrepEdgeId Edge, Circle3d? Label) upper)
    {
        lower = default;
        upper = default;
        var wallEdges = GetFaceEdgeIds(wall);
        var low = wallEdges.Intersect(GetFaceEdgeIds(prism.LowerFace)).ToArray();
        var high = wallEdges.Intersect(GetFaceEdgeIds(prism.UpperFace)).ToArray();
        if (low is not [var lowId] || high is not [var highId])
            return false;
        for (var i = 0; i < _edges.Length; i++)
            if (i != lowId.Index && i != highId.Index && _edges[i].CurveLabel is not null)
                return false;
        lower = (lowId, _edges[lowId.Index].CurveLabel is Circle3d lowLabel ? lowLabel : null);
        upper = (highId, _edges[highId.Index].CurveLabel is Circle3d highLabel ? highLabel : null);
        return true;
    }

    private static bool TryRoundKnifeProfile(PlanarProfileLoop original, KnifeChord chord, double radius, double proof,
        out PlanarProfileLoop rounded)
    {
        rounded = original;
        if (!TryClipKnifeProfile(original, chord, proof, out var clipped) || clipped.Segments.Length != 5)
            return false;
        var gap = -1;
        var segments = clipped.Segments.ToBuilder();
        for (var i = 0; i < segments.Count; i++)
        {
            if (segments[i] is not ProfileLine line ||
                !(line.Start.DistanceTo(chord.Plane) <= proof && line.End.DistanceTo(chord.Cylinder) <= proof ||
                  line.End.DistanceTo(chord.Plane) <= proof && line.Start.DistanceTo(chord.Cylinder) <= proof))
                continue;
            if (gap >= 0)
                return false;
            gap = i;
        }
        if (gap < 0)
            return false;

        var center = new Point2d(chord.Plane.X, radius);
        var a = segments[gap].Start.OffsetFrom(center);
        var b = segments[gap].End.OffsetFrom(center);
        var sweep = Math.Atan2(a.Cross(b), a.Dot(b));
        if (!(Math.Abs(sweep) > 0 && Math.Abs(sweep) < Math.PI &&
            Math.Abs(a.Length - radius) <= proof && Math.Abs(b.Length - radius) <= proof))
            return false;
        segments[gap] = new ProfileArc(center, radius, Math.Atan2(a.Y, a.X), sweep);
        rounded = new(segments.MoveToImmutable());
        return rounded.IsClosed(proof);
    }

    private bool TryFindKnifeRoundWall(CylinderFaceLabel label, out BrepFaceId wall)
    {
        wall = default;
        var support = new CylinderSurface3d(label.Frame, label.Radius);
        var found = false;
        for (var i = 0; i < _faces.Length; i++)
        {
            if (_faces[i].Plane is not null || !_faces[i].Surface.LiesOnAnalyticSupport(support))
                continue;
            if (found)
                return false;
            found = true;
            wall = new(i);
        }
        return found;
    }

    private bool AttachKnifeCapCircles(BrepFaceId wall, Frame3d frame, PrismGeometry prism, Circle3d? lower, Circle3d? upper, double proof)
    {
        var lowerFound = false;
        var upperFound = false;
        foreach (var id in GetFaceEdgeIds(wall))
        {
            var edge = _edges[id.Index];
            var a = frame.ToLocal(_vertices[edge.StartVertex!.Value.Index].Point).Z;
            var b = frame.ToLocal(_vertices[edge.EndVertex!.Value.Index].Point).Z;
            if (Math.Abs(a - prism.Lower) <= proof && Math.Abs(b - prism.Lower) <= proof)
            {
                if (lowerFound || lower is { } label && !AttachKnifeArcLabel(id, label))
                    return false;
                lowerFound = true;
            }
            if (Math.Abs(a - prism.Upper) <= proof && Math.Abs(b - prism.Upper) <= proof)
            {
                if (upperFound || upper is { } label && !AttachKnifeArcLabel(id, label))
                    return false;
                upperFound = true;
            }
        }
        return lowerFound && upperFound;
    }

    private bool AttachKnifeArcLabel(BrepEdgeId id, Circle3d label)
    {
        var edge = _edges[id.Index];
        if (HomogeneousBSplineCurve.MatchesConic(edge.Curve, label.Frame, label.Radius, label.Radius))
        {
            _edges[id.Index] = edge with { CurveLabel = label };
            return true;
        }
        if (edge.Curve is not BSplineCurve spline || edge.Interval != new ParameterInterval(0, 1))
            return false;
        var reversed = spline.Reverse();
        if (!HomogeneousBSplineCurve.MatchesConic(reversed, label.Frame, label.Radius, label.Radius))
            return false;

        for (var i = 0; i < _loops.Length; i++)
        {
            var loop = _loops[i];
            if (!loop.Edges.ToArray().Any(use => use.Edge == id))
                continue;
            var updated = new BrepTrim[loop.TrimCount];
            for (var j = 0; j < updated.Length; j++)
            {
                var trim = loop.GetTrim(j);
                if (trim.Edge == id)
                {
                    if (trim.ParameterCurve.DomainStart != 0 || trim.ParameterCurve.DomainEnd != 1)
                        return false;
                    var guide = trim.ParameterCurve switch
                    {
                        BSplineCurve curve => (ICurve3d)curve.Reverse(),
                        LineSegment3d line => new LineSegment3d(line.End, line.Start),
                        _ => null,
                    };
                    if (guide is null)
                        return false;
                    trim = trim with { IsReversed = !trim.IsReversed, ParameterCurve = guide };
                }
                updated[j] = trim;
            }
            _loops[i] = new(updated);
        }
        _edges[id.Index] = edge with { Curve = reversed, StartVertex = edge.EndVertex, EndVertex = edge.StartVertex, CurveLabel = label };
        return true;
    }
}
