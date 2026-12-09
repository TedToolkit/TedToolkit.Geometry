// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rectangular polygon event in blend/fillet_executive/p3.rs::refuse_polygons_taken_whole.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal static bool HasRectangularChamferTopology(Brep body, BrepEdgeId reference, double tolerance)
    {
        Span<int> masks = stackalloc int[8];
        Span<BrepFaceId> faces = stackalloc BrepFaceId[6];
        return TryReadRoundBox(body, reference, tolerance, masks, faces, out _, out _);
    }
}

public sealed partial class Brep
{
    internal bool TryChamferBoxFacePerimeter(BrepFaceId faceId, ReadOnlySpan<BrepEdgeId> selection,
        double setback, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result,
        out (Point3d Midpoint, double Depth, double? RetrySetback, Brep? Retry)? consumed)
    {
        result = null;
        consumed = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (selection.Length != 4 || _shells.Length != 2 || _regions.Length != 2 || !(Tolerance > 0))
            return false;

        try
        {
            var (origin, resolution) = ReadPlanarCellFrame(0, Tolerance);
            if (!ExactRoundBuilder.HasRectangularChamferTopology(this, selection[0], resolution) ||
                !TryReadFacePerimeterBox(origin, resolution, cancellationToken, out var supports, out var bounds))
                return false;

            var face = GetFace(faceId);
            var perimeter = GetLoop(face.Loops[0]).Edges;
            foreach (var use in perimeter)
                if (!selection.Contains(use.Edge))
                    return false;

            var cap = supports[faceId.Index];
            var axis = PerimeterAxis(cap.Normal);
            Span<double> spans = stackalloc double[3];
            for (var i = 0; i < spans.Length; i++)
            {
                var (width, residual) = FloatingPointExpansion.AddWithResidual(
                    PerimeterCoordinate(bounds.Max, i), -PerimeterCoordinate(bounds.Min, i));
                if (!(width > resolution && double.IsFinite(width)) || residual != 0)
                    return false;
                spans[i] = width;
            }
            var depth = Math.ScaleB(Math.Min(spans[(axis + 1) % 3], spans[(axis + 2) % 3]), -1);
            if (!(depth > resolution && spans[axis] > depth + resolution))
                return false;

            var owners = new BrepFaceId[4];
            var guides = new CrossingEndLine[4];
            for (var i = 0; i < selection.Length; i++)
            {
                var edge = GetEdge(selection[i]);
                var uses = GetRadialEdgeUses(selection[i]);
                if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
                    (uses[0].Face != faceId && uses[1].Face != faceId) ||
                    !TryReadCrossingEndLine(edge, origin, resolution, out guides[i]))
                    return false;
                var other = uses[0].Face == faceId ? uses[1].Face : uses[0].Face;
                if (PerimeterAxis(supports[other.Index].Normal) == axis || owners.AsSpan(0, i).Contains(other))
                    return false;
                owners[i] = other;
            }

            var first = GetEdge(selection[0]);
            var (remaining, roundoff) = FloatingPointExpansion.AddWithResidual(depth, -setback);
            // The limiting solver contributes its local edge zone, independent of the body zone.
            if (remaining < first.Tolerance || (remaining == first.Tolerance && roundoff <= 0))
            {
                var fit = Math.Max(0, depth - 1000 * first.Tolerance);
                var midpoint = first.Curve.Evaluate(first.Interval.Evaluate(.5));
                consumed = (midpoint, depth, null, null);
                if (fit > resolution && fit < depth && TryBuild(fit, out var candidate))
                    consumed = (midpoint, depth, fit, candidate);
                cancellationToken.ThrowIfCancellationRequested();
                return false;
            }

            return TryBuild(setback, out result);

            bool TryBuild(double width, [NotNullWhen(true)] out Brep? candidate) =>
                TryBuildBoxFacePerimeter(faceId, cap, supports, bounds, guides, owners, origin,
                    resolution, width, depth, cancellationToken, out candidate);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryReadFacePerimeterBox(Point3d origin, double resolution, CancellationToken cancellationToken,
        out PlanarCellSupport[] supports, out Bounds3d bounds)
    {
        supports = [];
        bounds = Bounds3d.Empty;
        foreach (var vertex in _vertices)
            bounds = bounds.Include(vertex.Point);
        foreach (var vertex in _vertices)
            for (var axis = 0; axis < 3; axis++)
            {
                var coordinate = PerimeterCoordinate(vertex.Point, axis);
                if (coordinate != PerimeterCoordinate(bounds.Min, axis) && coordinate != PerimeterCoordinate(bounds.Max, axis))
                    return false;
            }

        supports = ReadPlanarFaceSupports(new bool[_faces.Length], origin, resolution, cancellationToken);
        var found = 0;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            var normal = supports[i].Normal;
            var axis = PerimeterAxis(normal);
            if (axis < 0 || face.Plane is not { } plane || face.SurfaceLabel is not null || face.DraftedSurface is not null ||
                face.ScrewSweepDefinition is not null || face.OffsetDefinition is not null)
                return false;
            var side = normal.Dot(new Vector3d(1, 1, 1)) > 0;
            var level = PerimeterCoordinate(side ? bounds.Max : bounds.Min, axis);
            var bit = 1 << (axis * 2 + (side ? 1 : 0));
            if ((found & bit) != 0 || PerimeterCoordinate(plane.Origin, axis) != level ||
                OffsetCoordinate(plane.AxisU, axis) != 0 || OffsetCoordinate(plane.AxisV, axis) != 0)
                return false;
            found |= bit;
        }

        foreach (var edge in _edges)
            if (edge.Curve is not LineSegment3d line || edge.Interval != new ParameterInterval(0, 1) ||
                edge.CurveLabel is not null || edge.IsNativeBareLine.HasValue ||
                line.Start != GetVertex(edge.StartVertex!.Value).Point || line.End != GetVertex(edge.EndVertex!.Value).Point)
                return false;

        // An affine parameter trace and its spatial segment agree everywhere if both endpoints agree.
        foreach (var face in _faces)
            foreach (var use in GetLoop(face.Loops[0]).Edges)
            {
                var uv = use.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : use.ParameterCurve;
                if (use.ParameterCurve.DomainStart != 0 || use.ParameterCurve.DomainEnd != 1 ||
                    uv is not LineSegment3d trim || trim.Start.Z != 0 || trim.End.Z != 0)
                    return false;
                var line = (LineSegment3d)GetEdge(use.Edge).Curve;
                if (face.Plane!.Evaluate(trim.Start.X, trim.Start.Y) != line.Start ||
                    face.Plane.Evaluate(trim.End.X, trim.End.Y) != line.End)
                    return false;
            }
        return CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid;
    }

    private bool TryBuildBoxFacePerimeter(BrepFaceId faceId, PlanarCellSupport cap, PlanarCellSupport[] supports,
        Bounds3d originalBounds, CrossingEndLine[] guides, BrepFaceId[] owners, Point3d origin, double resolution,
        double width, double depth, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result)
    {
        result = null;
        if (!(width > resolution && depth - width > resolution))
            return false;

        PlanarCellSupport[] planes = [.. supports, default, default, default, default];
        var charts = new PlanarSurface3d?[planes.Length];
        for (var i = 0; i < supports.Length; i++)
            charts[i] = _faces[i].Plane;
        for (var i = 0; i < guides.Length; i++)
            if (!TryReadCrossingEndBevel(guides[i], cap, supports[owners[i].Index], width, resolution,
                    out _, out planes[supports.Length + i]))
                return false;

        var emitted = new List<int>(planes.Length);
        var cell = BrepPrimitives.BuildPlanarCell(planes, origin, 0, Tolerance, resolution, cancellationToken, emitted, charts);
        if (emitted.Count != planes.Length || cell._edges.Length != 20 || cell._vertices.Length != 12 ||
            !TryRetainPerimeterStock(cell, faceId, PerimeterAxis(cap.Normal), resolution, out var mapped, out var retained))
            return false;

        var roundoff = ((RoundedInterval)originalBounds.MaximumLength).TightMultiply(CertifiedGeometry.Gamma(256)).Low;
        if (!mapped.TryCoverPerimeterVertices(retained, roundoff, cancellationToken))
            return false;
        if (!CertifyPlanarChamferCorner(mapped, Tolerance, cancellationToken) ||
            !mapped.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
            return false;
        result = mapped;
        return true;
    }

    private bool TryRetainPerimeterStock(Brep cell, BrepFaceId cap, int axis, double resolution,
        [NotNullWhen(true)] out Brep? result, out bool[] retained)
    {
        result = null;
        retained = new bool[cell._vertices.Length];
        var top = new bool[_vertices.Length];
        foreach (var use in GetLoop(GetFace(cap).Loops[0]).Edges)
        {
            var edge = GetEdge(use.Edge);
            top[edge.StartVertex!.Value.Index] = true;
            top[edge.EndVertex!.Value.Index] = true;
        }
        var vertices = (BrepVertex[])cell._vertices.Clone();
        var preserved = new BrepVertexId?[_vertices.Length];
        for (var i = 0; i < _vertices.Length; i++)
        {
            if (top[i])
                continue;
            var index = Array.FindIndex(vertices, vertex => vertex.Point == _vertices[i].Point);
            if (index < 0 || retained[index])
                return false;
            preserved[i] = new(index);
            retained[index] = true;
            vertices[index] = _vertices[i];
        }

        var edges = (BrepEdge[])cell._edges.Clone();
        var trimUpdates = new Dictionary<BrepEdgeUseReference, BrepTrim>();
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < _edges.Length; i++)
        {
            var source = _edges[i];
            var start = preserved[source.StartVertex!.Value.Index];
            var end = preserved[source.EndVertex!.Value.Index];
            if (start is null && end is null)
                continue;

            var uses = GetRadialEdgeUses(new(i));
            if (uses.Length != 2)
                return false;
            var match = -1;
            var reverse = false;
            for (var j = 0; j < edges.Length; j++)
            {
                var edge = edges[j];
                var reversed = Fits(edge.EndVertex, edge.StartVertex, start, end);
                if (!reversed && !Fits(edge.StartVertex, edge.EndVertex, start, end))
                    continue;
                var sides = cell.GetRadialEdgeUses(new(j));
                if (sides.Length != 2 ||
                    !(sides[0].Face == uses[0].Face && sides[1].Face == uses[1].Face ||
                      sides[1].Face == uses[0].Face && sides[0].Face == uses[1].Face))
                    continue;
                if (match >= 0 || radial[j] is not null)
                    return false;
                match = j;
                reverse = reversed;
            }
            if (match < 0)
                return false;

            var output = edges[match];
            var a = (reverse ? output.EndVertex : output.StartVertex)!.Value;
            var b = (reverse ? output.StartVertex : output.EndVertex)!.Value;
            var line = (LineSegment3d)source.Curve;
            var delta = PerimeterCoordinate(line.End, axis) - PerimeterCoordinate(line.Start, axis);
            var clock = start.HasValue && end.HasValue ? source.Interval :
                new ParameterInterval(start.HasValue ? 0 : Station(a), end.HasValue ? 1 : Station(b));
            if (!(clock.Min >= 0 && clock.Max <= 1 && clock.Min < clock.Max) ||
                (!start.HasValue && !(clock.Min > 0)) || (!end.HasValue && !(clock.Max < 1)) ||
                !(line.Evaluate(clock.Min).OffsetFrom(vertices[a.Index].Point).Length <= resolution) ||
                !(line.Evaluate(clock.Max).OffsetFrom(vertices[b.Index].Point).Length <= resolution))
                return false;

            edges[match] = source with { StartVertex = a, EndVertex = b, Interval = clock };
            var outputUses = cell.GetRadialEdgeUses(new(match)).ToArray();
            radial[match] = new BrepEdgeUseReference[2];
            for (var u = 0; u < uses.Length; u++)
            {
                var originalUse = uses[u];
                var newUse = outputUses.Single(use => use.Face == originalUse.Face);
                var oldTrim = GetLoop(GetFace(originalUse.Face).Loops[0]).GetTrim(originalUse.TrimIndex);
                var trim = cell.GetLoop(cell.GetFace(newUse.Face).Loops[0]).GetTrim(newUse.TrimIndex);
                var held = oldTrim.ParameterCurve;
                if (clock != source.Interval)
                    held = new BoundedUvCurve(held is BoundedUvCurve bounded ? bounded.Source : held, clock);
                var flipped = trim.IsReversed ^ reverse;
                trimUpdates.Add(newUse, trim with { IsReversed = flipped, ParameterCurve = held });
                radial[match]![u] = newUse with { IsUpper = flipped };
            }

            double Station(BrepVertexId vertex) =>
                (PerimeterCoordinate(vertices[vertex.Index].Point, axis) - PerimeterCoordinate(line.Start, axis)) / delta;
        }

        var loops = (BrepLoop[])cell._loops.Clone();
        var faces = (BrepFace[])cell._faces.Clone();
        for (var i = 0; i < _faces.Length; i++)
        {
            var id = faces[i].Loops[0];
            var loop = loops[id.Index];
            var trims = new BrepTrim[loop.TrimCount];
            for (var j = 0; j < trims.Length; j++)
            {
                var trim = loop.GetTrim(j);
                trims[j] = trimUpdates.GetValueOrDefault(new(new(i), 0, j, trim.IsReversed), trim);
            }
            loops[id.Index] = new(trims);
            faces[i] = _faces[i].WithLoops([id], faces[i].FirstSideIsReversed);
        }
        result = new(vertices, edges, loops, faces, cell._shells, cell._regions, radial, tolerance: Tolerance);
        return true;

        static bool Fits(BrepVertexId? a, BrepVertexId? b, BrepVertexId? start, BrepVertexId? end) =>
            (!start.HasValue || a == start) && (!end.HasValue || b == end);
    }

    private bool TryCoverPerimeterVertices(bool[] retained, double roundoff, CancellationToken cancellationToken)
    {
        var zones = new double[_vertices.Length];
        for (var i = 0; i < _edges.Length; i++)
            foreach (var use in GetRadialEdgeUses(new(i)))
                for (var endpoint = 0; endpoint < 2; endpoint++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trim = GetLoop(GetFace(use.Face).Loops[0]).GetTrim(use.TrimIndex);
                    var edge = _edges[i];
                    var vertex = ((endpoint == 1) == trim.IsReversed ? edge.StartVertex : edge.EndVertex)!.Value;
                    if (retained[vertex.Index])
                        continue;
                    if (GetEdgeUseVertexGap(use, endpoint == 1) is not { FaceFoot: { } foot } sample || sample.Vertex != vertex)
                        return false;
                    var atEnd = sample.EdgeParameter == edge.Interval.Max;
                    var lift = trim.ParameterCurve.Evaluate(sample.EdgeParameter, atEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
                    var face = GetFace(use.Face);
                    var held = face.Surface.Evaluate(lift.X, lift.Y);
                    if (!CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, sample.EdgePoint, out var spatial) ||
                        !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, held, out var parameter) ||
                        !CurveGapQueries.TryBoundPointDistance(sample.VertexPoint, foot.Point, out var projected))
                        return false;
                    var distance = Math.Max(spatial, Math.Max(parameter, Math.Max(projected, foot.Distance)));
                    var zone = ((RoundedInterval)distance).TightMultiply(4).High;
                    if (!(distance <= roundoff && zone <= Tolerance))
                        return false;
                    zones[vertex.Index] = Math.Max(zones[vertex.Index], zone);
                }
        // No previously held vertex zone is changed.
        for (var i = 0; i < zones.Length; i++)
            if (zones[i] > 0)
                _vertices[i] = _vertices[i] with { Tolerance = zones[i] };
        return true;
    }

    private static int PerimeterAxis(Vector3d value) => value switch
    {
        { X: 1 or -1, Y: 0, Z: 0 } => 0,
        { X: 0, Y: 1 or -1, Z: 0 } => 1,
        { X: 0, Y: 0, Z: 1 or -1 } => 2,
        _ => -1,
    };

    private static double PerimeterCoordinate(Point3d point, int axis) => axis == 0 ? point.X : axis == 1 ? point.Y : point.Z;

    private static double OffsetCoordinate(Vector3d vector, int axis) => axis == 0 ? vector.X : axis == 1 ? vector.Y : vector.Z;
}
