// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Cone::create_offset_surface in surface/cone/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep OffsetConicalFace(ConeSurface3d cone, Point3d point, Vector3d normal, double distance, DetachedOffsetLineage? lineage)
    {
        var face = _faces[0];
        var form = face.NurbsForm;
        var local = cone.Frame.ToLocal(point);
        var radial = cone.Frame.ToWorld(new Vector3d(local.X, local.Y, 0));
        var signedDistance = distance * Math.CopySign(1, normal.Dot(radial));
        var (sine, cosine) = Math.SinCos(cone.HalfAngleRadians);
        var axialShift = -signedDistance * sine;
        var radialShift = signedDistance * cosine;
        var (offset, collapsedSide) = OffsetConeForm(form, cone, axialShift, radialShift);
        var newRadius = cone.RadiusAtOrigin + radialShift;
        var frame = collapsedSide == SurfaceBoundarySides.None
            ? cone.Frame.Translate(cone.Frame.ZAxis.Scale(axialShift))
            : cone.Frame.Translate(cone.Frame.ZAxis.Scale(axialShift - newRadius / cone.Slope));
        var label = new ConeFaceLabel(frame, collapsedSide == SurfaceBoundarySides.None ? newRadius : 0, cone.HalfAngleRadians);
        var sides = TryReadOffsetSplineSides(face);
        if (collapsedSide != SurfaceBoundarySides.None)
            return sides is null ? ReplaceRegularOffsetChart(offset, label, null, collapsedSide, lineage: lineage) :
                ReplaceOffsetSplineChart(offset, label, sides, collapsedSide, lineage);
        if (!HasSingularOffsetTrims())
            return ReplaceRegularOffsetChart(offset, label, sides);

        var sheet = ReplaceRegularOffsetChart(offset, label, null, openSingularTrims: true, lineage: lineage);
        foreach (var loopId in face.Loops)
        {
            var source = GetLoop(loopId);
            for (var i = 0; i < source.TrimCount; i++)
            {
                if (source.GetTrim(i).SingularVertex is not { } pole ||
                    _edges.Count(edge => edge.StartVertex == pole || edge.EndVertex == pole) != 1)
                    continue;
                var trim = sheet.GetLoop(loopId).GetTrim(i);
                if (trim.Edge is { } rim && sheet.GetEdge(rim) is { StartVertex: { } start, EndVertex: { } end } && start == end)
                {
                    var capped = sheet.CapConicalOffset(rim, trim.IsReversed, GetVertex(pole).Point, cone.Frame, axialShift, signedDistance);
                    lineage?.Faces.Add(-1);
                    lineage?.Edges.Add(-1);
                    lineage?.Vertices?.Add(-1);
                    return capped;
                }
            }
        }
        return sheet;
    }

    private Brep ReplaceOffsetSplineChart(BSplineSurface offset, IBrepFaceLabel? label, SplineSheetSide[] sides,
        SurfaceBoundarySides collapsedSide = SurfaceBoundarySides.None, DetachedOffsetLineage? lineage = null)
    {
        var face = _faces[0];
        var form = face.NurbsForm;
        var bounds = offset.ActiveSurfaceBounds;
        var trimmed = form.ActiveSurfaceBounds != bounds || collapsedSide != SurfaceBoundarySides.None;
        var trims = new BrepTrim[sides.Length];
        var vertices = (BrepVertex[])_vertices.Clone();
        var edges = (BrepEdge[])_edges.Clone();
        var mappedEdges = new bool[edges.Length];
        var trimTolerance = Math.Max(Tolerance, 1e-12);
        var radialUses = _authoredRadialUses;
        BrepEdgeId? removedEdge = null;
        BrepVertexId? apex = null;
        BrepVertexId? removedVertex = null;
        if (collapsedSide != SurfaceBoundarySides.None)
        {
            var rimTrim = sides.Single(side => side.Side == collapsedSide).Trim;
            removedEdge = rimTrim.Edge;
            apex = rimTrim.SingularVertex;
            if (removedEdge is { } id)
            {
                var rim = _edges[id.Index];
                apex = rim.StartVertex ?? throw new NotSupportedException("The collapsed rim must have endpoint vertices.");
                var end = rim.EndVertex ?? throw new NotSupportedException("The collapsed rim must have endpoint vertices.");
                if (end != apex)
                    removedVertex = end;
            }
        }
        var mappedVertices = new bool[vertices.Length];
        for (var i = 0; i < sides.Length; i++)
        {
            var side = sides[i];
            var trim = side.Trim.ParameterCurve;
            var trimInterval = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
            var trimSpline = ReadPolynomialSplineSheetTrim(trim, trimInterval);
            var uvChord = new LineSegment3d(side.Start, side.End).ToBSplineCurve();
            if (!trimSpline.FitsAlignedCurve(uvChord, 1e-12))
                throw new NotSupportedException("The offset requires an affine isoparametric trim on each side.");

            var start = Clip(side.Start);
            var end = Clip(side.End);
            var movedSide = side with { Start = start, End = end };
            if (side.Trim.Edge is not { } id)
            {
                if (side.Side == collapsedSide)
                {
                    Assign(apex, offset.Evaluate(start.X, start.Y));
                    trims[i] = new(null, apex, side.Trim.IsReversed, MovedTrim(trimInterval));
                }
                else
                    throw new NotSupportedException("The offset could not place the singular boundary.");
                continue;
            }
            var old = _edges[id.Index];
            if (BrepCurveGeometry.ReadExactAffineSpline(old.Curve, old.Interval) is not { } oldSpline ||
                !IsoSection(form, side).FitsAlignedCurve(oldSpline, trimTolerance))
                throw new NotSupportedException("The offset requires each spatial boundary to match its isoparametric trim.");
            if (side.Side == collapsedSide)
            {
                var pole = offset.Evaluate(start.X, start.Y);
                Assign(apex, pole);
                trims[i] = new(null, apex, side.Trim.IsReversed, MovedTrim(old.Interval));
                continue;
            }
            var interval = new ParameterInterval(MapParameter(start), MapParameter(end));
            var section = IsoSection(offset, movedSide).Reparameterize(interval);
            trims[i] = !trimmed ? side.Trim : side.Trim with
            {
                ParameterCurve = MovedTrim(interval),
            };
            if (mappedEdges[id.Index])
            {
                if (edges[id.Index].Interval != interval || edges[id.Index].Curve is not BSplineCurve first ||
                    !first.FitsAlignedCurve(section, trimTolerance))
                    throw new ArithmeticException("The offset separated the parameterization of a shared seam.");
            }
            else
            {
                ICurve3d? curveLabel = old.CurveLabel is Circle3d && section.TryReadOffsetCircle(trimTolerance, out var circle, out _)
                    ? circle : null;
                edges[id.Index] = old with { Curve = section, Interval = interval, CurveLabel = curveLabel };
                mappedEdges[id.Index] = true;
            }
            Assign(old.StartVertex, section.Evaluate(section.DomainStart));
            Assign(old.EndVertex, section.Evaluate(section.DomainEnd));

            BSplineCurve MovedTrim(ParameterInterval range) =>
                new LineSegment3d(start, end).ToBSplineCurve().Reparameterize(range);

            double MapParameter(Point3d uv)
            {
                if (uv == side.Start)
                    return old.Interval.Min;
                if (uv == side.End)
                    return old.Interval.Max;
                var from = side.FixedU ? side.Start.Y : side.Start.X;
                var to = side.FixedU ? side.End.Y : side.End.X;
                var at = side.FixedU ? uv.Y : uv.X;
                return old.Interval.Evaluate((at - from) / (to - from));
            }
        }

        var updated = new BrepFace(offset, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute,
            trimmed ? bounds : face.ModeledDomain, label);
        if (removedEdge is not { } removed)
            return new(vertices, edges, trimmed ? [new(trims)] : _loops, [updated], _shells,
                _regions, radialUses, tolerance: Tolerance);

        var remainingVertices = vertices.Where((_, index) => index != removedVertex?.Index).ToArray();
        var remainingEdges = edges.Where((_, index) => index != removed.Index).Select(edge => edge with
        {
            StartVertex = RemapVertex(edge.StartVertex),
            EndVertex = RemapVertex(edge.EndVertex),
        }).ToArray();
        for (var i = 0; i < trims.Length; i++)
            trims[i] = trims[i].Edge is { } edge
                ? trims[i] with { Edge = new(edge.Index > removed.Index ? edge.Index - 1 : edge.Index) }
                : trims[i] with { SingularVertex = RemapVertex(trims[i].SingularVertex) };
        radialUses = radialUses?.Where((_, index) => index != removed.Index).ToArray();
        lineage?.Edges.RemoveAt(removed.Index);
        if (lineage?.Vertices is { } origins && removedVertex is { } omitted && apex is { } tip)
        {
            // The surviving upper angular side supplies the first copy to the common pole.
            var angularSide = collapsedSide is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU
                ? SurfaceBoundarySides.MaximumV : SurfaceBoundarySides.MaximumU;
            var adjacent = GetEdge(sides.Single(side => side.Side == angularSide).Trim.Edge!.Value);
            var firstSource = adjacent.StartVertex == tip || adjacent.EndVertex == tip ? tip : omitted;
            var secondSource = firstSource == tip ? omitted : tip;
            var second = origins[secondSource.Index];
            origins[tip.Index] = origins[firstSource.Index];
            origins.RemoveAt(omitted.Index);
            lineage.VertexCopies.Add((second, RemapVertex(tip)!.Value.Index));
        }
        return new(remainingVertices, remainingEdges, [new(trims)], [updated], _shells, _regions, radialUses, tolerance: Tolerance);

        Point3d Clip(Point3d uv) => new(Math.Clamp(uv.X, bounds.Min.X, bounds.Max.X), Math.Clamp(uv.Y, bounds.Min.Y, bounds.Max.Y), 0);

        BrepVertexId? RemapVertex(BrepVertexId? old)
        {
            var vertex = old == removedVertex && removedVertex.HasValue ? apex : old;
            return vertex is { } id && removedVertex is { } omitted && id.Index > omitted.Index ? new(id.Index - 1) : vertex;
        }

        void Assign(BrepVertexId? vertex, Point3d position)
        {
            if (vertex is not { } id)
                throw new NotSupportedException("A regular offset boundary requires endpoint vertices.");
            if (removedVertex == id)
                id = apex!.Value;
            var previous = vertices[id.Index];
            if (mappedVertices[id.Index] && position.OffsetFrom(previous.Point).Length > trimTolerance)
                throw new ArithmeticException("The offset separated adjacent boundary endpoints.");
            if (!mappedVertices[id.Index])
                vertices[id.Index] = previous with { Point = position };
            mappedVertices[id.Index] = true;
        }
    }

    private static BSplineCurve IsoSection(BSplineSurface surface, SplineSheetSide side)
    {
        var iso = side.FixedU ? surface.CreateIsoCurveAtU(side.Start.X) : surface.CreateIsoCurveAtV(side.Start.Y);
        var reversed = side.FixedU ? side.Start.Y > side.End.Y : side.Start.X > side.End.X;
        return reversed ? iso.Reverse() : iso;
    }

    internal static (BSplineSurface Form, SurfaceBoundarySides CollapsedSide) OffsetConeForm(
        BSplineSurface form, ConeSurface3d cone, double axialShift, double radialShift)
    {
        var angularU = form.DegreeV == 1 && form.ControlPointCountV == 2 && form.DegreeU >= 2;
        var angularV = form.DegreeU == 1 && form.ControlPointCountU == 2 && form.DegreeV >= 2;
        if (form.Weights.IsEmpty || !(angularU || angularV))
            throw new NotSupportedException("A conical offset requires a circular profile and two meridian rows.");

        // Divide by the radius of the row, rather than the length of its control vector. A rational
        // arc's middle control extends past the circle and must keep that same projective scale.
        var points = form.ControlPoints.ToArray();
        var weights = form.Weights;
        var meridian = angularU ? 1 : form.ControlPointCountV;
        var angular = angularU ? form.ControlPointCountV : 1;
        var count = points.Length / 2;
        var first = cone.Frame.ToLocal(points[0]);
        var second = cone.Frame.ToLocal(points[meridian]);
        var radius0 = Math.FusedMultiplyAdd(first.Z, cone.Slope, cone.RadiusAtOrigin);
        var radius1 = Math.FusedMultiplyAdd(second.Z, cone.Slope, cone.RadiusAtOrigin);
        var scale = Math.Max(radius0, radius1);
        var roundoff = Math.Max(scale, cone.Frame.Origin.MaximumMagnitude) * CertifiedGeometry.Gamma(128);
        if (radius0 < -roundoff || radius1 < -roundoff || scale <= roundoff)
            throw new NotSupportedException("The chart must cover one positive-radius branch of a cone.");
        radius0 = radius0 <= roundoff ? 0 : radius0;
        radius1 = radius1 <= roundoff ? 0 : radius1;
        var shifted0 = radius0 + radialShift;
        var shifted1 = radius1 + radialShift;
        if (shifted0 <= roundoff && shifted1 <= roundoff)
            throw new InvalidOperationException("The conical offset has no positive-radius section.");

        var referenceWeightRatio = weights[meridian] / weights[0];
        for (var i = 0; i < count; i++)
        {
            var index = i * angular;
            var other = index + meridian;
            var a = cone.Frame.ToLocal(points[index]);
            var b = cone.Frame.ToLocal(points[other]);
            var radial0 = new Vector3d(a.X, a.Y, 0);
            var radial1 = new Vector3d(b.X, b.Y, 0);
            var spoke = (radius0 >= radius1 ? radial0 : radial1).Scale(1 / scale);
            var ratio = weights[other] / weights[index];
            if (!(Math.Abs(a.Z - first.Z) <= roundoff && Math.Abs(b.Z - second.Z) <= roundoff &&
                spoke.Scale(radius0).Subtract(radial0).Length <= roundoff &&
                spoke.Scale(radius1).Subtract(radial1).Length <= roundoff &&
                Math.Abs(ratio - referenceWeightRatio) <= Math.Abs(referenceWeightRatio) * CertifiedGeometry.Gamma(32)))
                throw new NotSupportedException("The two conical rows do not share one angular spline basis.");

            points[index] = cone.Frame.ToWorld(new Point3d(shifted0 * spoke.X, shifted0 * spoke.Y, a.Z + axialShift));
            points[other] = cone.Frame.ToWorld(new Point3d(shifted1 * spoke.X, shifted1 * spoke.Y, b.Z + axialShift));
        }
        var shifted = BSplineSurface.CreateUnclamped(form.DegreeU, form.DegreeV, points, form.KnotsU, form.KnotsV, weights);
        if (shifted0 > roundoff && shifted1 > roundoff)
            return (shifted, SurfaceBoundarySides.None);

        var atStart = shifted0 <= roundoff;
        var fraction = atStart && shifted0 >= 0 ? 0 : !atStart && shifted1 >= 0 ? 1 :
            -shifted0 / (referenceWeightRatio * shifted1 - shifted0);
        var bounds = form.ActiveSurfaceBounds;
        var meridianDomain = angularU ? bounds.V : bounds.U;
        var parameter = meridianDomain.Evaluate(fraction);
        var collapsed = angularU
            ? atStart ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MaximumV
            : atStart ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MaximumU;
        var clip = angularU
            ? new Bounds2d(bounds.Min.X, atStart ? parameter : bounds.Min.Y, bounds.Max.X, atStart ? bounds.Max.Y : parameter)
            : new(atStart ? parameter : bounds.Min.X, bounds.Min.Y, atStart ? bounds.Max.X : parameter, bounds.Max.Y);
        if (!(clip.Width > 0 && clip.Height > 0))
            throw new InvalidOperationException("The remaining conical parameter range is not representable.");

        var trimmed = shifted.Extract(clip);
        points = trimmed.ControlPoints.ToArray();
        var tip = cone.Frame.Origin.Along(cone.Frame.ZAxis, axialShift - (cone.RadiusAtOrigin + radialShift) / cone.Slope);
        var trimmedCount = angularU ? trimmed.ControlPointCountU : trimmed.ControlPointCountV;
        var trimmedAngular = angularU ? trimmed.ControlPointCountV : 1;
        var trimmedMeridian = angularU ? 1 : trimmed.ControlPointCountV;
        for (var i = 0; i < trimmedCount; i++)
            points[i * trimmedAngular + (atStart ? 0 : trimmedMeridian)] = tip;
        return (BSplineSurface.CreateUnclamped(trimmed.DegreeU, trimmed.DegreeV, points, trimmed.KnotsU, trimmed.KnotsV,
            trimmed.Weights), collapsed);
    }
}
