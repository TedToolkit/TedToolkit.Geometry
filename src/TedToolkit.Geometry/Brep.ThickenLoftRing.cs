// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the offset intersections, gap bridges and closing walls of SolidCore's
// solidcore-offset/src/offset/offset_executive and offset_geometry_creation.rs (#29124).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record LoftRingPatch(BSplineSurface Form, BrepEdgeUse Foot, BrepEdgeUse Rim, BrepEdgeId Start,
        BrepEdgeId End, Vector3d Chord)
    {
        internal ParameterInterval Range => Form.ActiveSurfaceBounds.V;
    }

    private sealed record LoftRingOffset(LoftRingPatch Patch, OffsetSurface3d Exact, BSplineSurface Fit);

    private readonly record struct LoftRingEnd(BrepEdgeId Crease, BSplineCurve Trim, BrepVertexId Foot,
        BrepVertexId Rim, double Parameter, BrepEdgeUse? Bridge);

    private Brep? TryThickenLoftRing(double thickness, double? tolerance, CancellationToken cancellationToken)
    {
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length, _shells.Length) != (4, 12, 8, 4, 1) ||
            !IsOrientedSheet || !(double.IsFinite(reach) && reach >= Tolerance && reach > 0) ||
            !(thickness >= 2 * reach && thickness <= 1e6))
            return null;
        cancellationToken.ThrowIfCancellationRequested();
        var limit = Tolerance > 0 ? Tolerance : reach;
        try
        {
            var sides = _shells[0].AuthoredFaces;
            if (sides.Length is not (4 or 8) || sides[..4].ToArray().Distinct().Count() != 4 ||
                CheckTopology(cancellationToken).Length != 0)
                return null;
            for (var i = 0; i < 4; i++)
                if (sides[i].IsReversed || sides.Length == 8 && sides[i + 4] != (sides[i] with { IsReversed = true }))
                    return null;
            if (_vertices.Any(vertex => vertex.Tolerance > reach || vertex.MassAttribute is not null) ||
                _edges.Any(edge => edge.Tolerance > reach || edge.CurveLabel is not null || edge.MassAttribute is not null ||
                    !edge.StartVertex.HasValue || !edge.EndVertex.HasValue || edge.StartVertex == edge.EndVertex))
                return null;

            var patches = new LoftRingPatch[4];
            for (var i = 0; i < patches.Length; i++)
            {
                if (ReadLoftRingPatch(_faces[i], thickness, limit, cancellationToken) is not { } patch)
                    return null;
                patches[i] = patch;
            }
            // Each crease starts at a tangent join and runs between a short and a long rim.
            // Order by the actual chords so a permutation of the face IDs does not change the joins.
            Array.Sort(patches, (a, b) => a.Chord.Length.CompareTo(b.Chord.Length));
            if (patches[2].Chord.Length - patches[1].Chord.Length <= limit ||
                patches[0].Chord.Add(patches[1].Chord).Length > limit ||
                patches[2].Chord.Add(patches[3].Chord).Length > limit ||
                !patches[0].Chord.TryNormalizeDirection(out var along) ||
                Math.Abs(along.Dot(patches[2].Chord)) > limit ||
                !along.Cross(patches[2].Chord).TryNormalizeDirection(out var axis))
                return null;
            for (var i = 0; i < 2; i++)
            {
                var shortSide = patches[i];
                var before = Array.FindIndex(patches, 2, p => p.End == shortSide.Start);
                var after = Array.FindIndex(patches, 2, p => p.Start == shortSide.End);
                if (before < 2 || after < 2 || before == after)
                    return null;
            }

            var offsets = new LoftRingOffset[4];
            for (var i = 0; i < offsets.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var patch = patches[i];
                var margin = 1.5 * thickness * patch.Range.Length / patch.Chord.Length;
                var extended = patch.Form.ContinueEndpointSpanTo(patch.Range.Min - margin, SurfaceParameterAxis.V)
                    .ContinueEndpointSpanTo(patch.Range.Max + margin, SurfaceParameterAxis.V);
                // The natural normals run into this ring. Extend each V end before fitting so
                // the error certificate also covers the parts retained beyond the original rim.
                if (extended.CheckOffsetRegularity(-thickness, cancellationToken: cancellationToken).Status != SurfaceOffsetRegularity.Regular ||
                    !extended.TryFitNormalOffset(-thickness, limit / 4, out var fit, out _, cancellationToken) ||
                    fit.ActiveSurfaceBounds != extended.ActiveSurfaceBounds ||
                    !axis.Cross(patch.Chord).TryNormalizeDirection(out var transverse) ||
                    !SurfaceIntersections.CertifyInjectiveProjection(fit, fit.ActiveSurfaceBounds, transverse))
                    return null;
                offsets[i] = new(patch, new(extended, -thickness), fit);
            }
            return BuildLoftRing(offsets, reach, limit, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private LoftRingPatch? ReadLoftRingPatch(BrepFace face, double thickness, double limit, CancellationToken cancellationToken)
    {
        var form = face.NurbsForm;
        if (face.FirstSideIsReversed || face.Tolerance > limit || face.MassAttribute is not null ||
            face.DraftedSurface is not null || face.ScrewSweepDefinition is not null ||
            form is not { DegreeU: 1, DegreeV: 4, ControlPointCountU: 2, ControlPointCountV: <= 11 } ||
            form.Weights.IsEmpty || form.ActiveSurfaceBounds.U != BentLoftClock ||
            face.ModeledDomain is { } modeled && modeled != form.ActiveSurfaceBounds)
            return null;
        var chart = ReadSplineFaceSides(face);
        var domain = form.ActiveSurfaceBounds;
        var uses = new Dictionary<SurfaceBoundarySides, BrepEdgeUse>();
        foreach (var side in chart)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var range = side.FixedU ? domain.V : domain.U;
            if (side.Trim.Edge is not { } id || GetRadialEdgeUses(id).Length != (side.FixedU ? 1 : 2) ||
                side.Trim.IsReversed != (side.Side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumV) ||
                (side.FixedU ? side.Start.Y : side.Start.X) != range.Min || GetEdge(id).Interval != range ||
                side.Trim.ParameterCurve.DomainStart != range.Min || side.Trim.ParameterCurve.DomainEnd != range.Max ||
                ReadPolynomialSplineSheetTrim(side.Trim.ParameterCurve, range) is not { Degree: 1, ControlPoints.Length: 2 } map ||
                BrepCurveGeometry.ReadExactAffineSpline(GetEdge(id).Curve, range) is not { } curve ||
                !CurveGapQueries.TryBoundLiftGapInDomain(curve, map, form, domain, range, limit / 4, cancellationToken,
                    out _, usePolynomialPieces: true))
                return null;
            uses.Add(side.Side, new(id, side.Trim.IsReversed, side.Trim.ParameterCurve));
        }
        var rim = form.CreateIsoCurveAtU(1);
        var chord = rim.ControlPoints[^1].OffsetFrom(rim.ControlPoints[0]);
        var line = new BSplineCurve(1, [rim.ControlPoints[0], rim.ControlPoints[^1]],
            [domain.V.Min, domain.V.Min, domain.V.Max, domain.V.Max]);
        if (!(chord.Length > 8 * thickness) ||
            !CurveGapQueries.TryProveSplineCorrespondence(rim, line, domain.V, limit / 4, cancellationToken, out _))
            return null;
        foreach (var v in new[] { domain.V.Min, domain.V.Max })
            if (!(form.Evaluate(1, v).OffsetFrom(form.Evaluate(0, v)).Length > 8 * thickness))
                return null;
        return new(form, uses[SurfaceBoundarySides.MinimumU], uses[SurfaceBoundarySides.MaximumU],
            uses[SurfaceBoundarySides.MinimumV].Edge, uses[SurfaceBoundarySides.MaximumV].Edge, chord);
    }

    private Brep? BuildLoftRing(LoftRingOffset[] offsets, double reach, double limit, CancellationToken cancellationToken)
    {
        var vertices = new List<BrepVertex>(_vertices);
        var edges = new List<BrepEdge>(_edges);
        var loops = new List<BrepLoop>(_loops);
        var faces = new List<BrepFace>(_faces);
        var outward = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceUse(new(i), false)).ToList();
        var joins = new Dictionary<(BrepEdgeId Edge, bool Long), LoftRingEnd>();
        var corners = new List<(BrepVertexId Source, BrepVertexId First, BrepVertexId Second, BrepEdgeId Bridge, bool Reverse)>();
        for (var i = 0; i < 2; i++)
        {
            var a = offsets[i];
            // Only the solve on the long rim needs the short patch continued past U=1.
            // That U extension contributes no material to the resulting skin.
            var extra = ((BSplineSurface)a.Exact.Basis).ContinueEndpointSpanTo(1.125, SurfaceParameterAxis.U);
            var overrun = new OffsetSurface3d(extra, a.Exact.Distance);
            foreach (var atEnd in new[] { false, true })
            {
                cancellationToken.ThrowIfCancellationRequested();
                var shared = atEnd ? a.Patch.End : a.Patch.Start;
                var b = offsets.Skip(2).Single(other => (atEnd ? other.Patch.Start : other.Patch.End) == shared);
                var va = atEnd ? a.Patch.Range.Max : a.Patch.Range.Min;
                var vb = atEnd ? b.Patch.Range.Min : b.Patch.Range.Max;
                if (ReadLoftRingCrease(a, b, va, vb, atEnd, limit, cancellationToken) is not { } crease ||
                    !TrySolveLoftRingStation(b.Exact, overrun, vb, va, 1, limit / 4096, out var end) ||
                    !(end.Second.X > 1 && (atEnd ? end.First.Y < vb : end.First.Y > vb)))
                    return null;

                var first = crease.Spatial.ControlPoints[^1];
                var last = end.Spatial;
                var from = crease.Second.ControlPoints[^1];
                if (!(from.X < 1 && last.OffsetFrom(first).Length > 2 * limit) ||
                    !LineSegment3d.TryCreate(first, last, out var bridge) ||
                    LoftRingBridgeTrim(b.Fit, from, new(1, end.First.Y, 0), bridge, limit, cancellationToken) is not { } trim)
                    return null;

                var foot = AddVertex(crease.Spatial.ControlPoints[0]);
                var shortEnd = AddVertex(first);
                var longEnd = AddVertex(last);
                var ruling = AddEdge(crease.Spatial, foot, shortEnd);
                var gap = AddEdge(bridge, shortEnd, longEnd);
                joins.Add((shared, false), new(ruling, crease.First, foot, shortEnd, crease.First.ControlPoints[^1].Y, null));
                joins.Add((shared, true), new(ruling, crease.Second, foot, longEnd, end.First.Y, new(gap, !atEnd, trim)));
                corners.Add((GetEdge(shared).EndVertex!.Value, shortEnd, longEnd, gap, !atEnd));
            }
        }

        // Pair each original rail with its own offset. The bridge belongs to the long
        // patch loop only and must never be used as the section of a ruled wall.
        var walls = new OpenSheetWalls(vertices, edges, loops, faces, outward, reach);
        for (var i = 0; i < offsets.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (patch, _, form) = offsets[i];
            var a = joins[(patch.Start, i >= 2)];
            var b = joins[(patch.End, i >= 2)];
            var top = new ParameterInterval(a.Parameter, b.Parameter);
            var lower = AddEdge(form.CreateIsoCurveAtU(0, patch.Range), a.Foot, b.Foot);
            var upper = AddEdge(form.CreateIsoCurveAtU(1, top), a.Rim, b.Rim);
            var boundary = new List<BrepEdgeUse>
            {
                new(lower, true, IsoTrim(0, patch.Range)),
                new(a.Crease, false, a.Trim),
            };
            if (a.Bridge is { } start)
                boundary.Add(start);
            boundary.Add(new(upper, false, IsoTrim(1, top)));
            if (b.Bridge is { } end)
                boundary.Add(end);
            boundary.Add(new(b.Crease, true, b.Trim));
            outward.Add(new(new(faces.Count), true));
            faces.Add(new BrepFace(form, [new(loops.Count)]).WithTolerance(limit));
            loops.Add(new(boundary.ToArray()));
            walls.Add(patch.Foot, lower, reverseFirst: false);
            walls.Add(patch.Rim, upper, reverseFirst: false);
        }

        foreach (var (source, a, b, bridge, reverse) in corners)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var plane = PlanarSurface3d.FromPoints(vertices[source.Index].Point, vertices[a.Index].Point, vertices[b.Index].Point);
            outward.Add(new(new(faces.Count), reverse));
            faces.Add(new(plane, new(0, 0, 1, 1), [new(loops.Count)]));
            loops.Add(new BrepLoop(new BrepEdgeUse[]
            {
                new(walls.Connector(source, a), false, new LineSegment3d(default, new(1, 0, 0))),
                new(bridge, false, new LineSegment3d(new(1, 0, 0), new(0, 1, 0))),
                new(walls.Connector(source, b), true, new LineSegment3d(default, new(0, 1, 0))),
            }));
        }
        var sides = outward.ToArray();
        var solid = new Brep([.. vertices], [.. edges], [.. loops], [.. faces],
            [new(new(0), sides), new(new(1), Array.ConvertAll(sides, side => side with { IsReversed = !side.IsReversed }))],
            [new(true, [new(0)]), new(false, [new(1)])], reach);
        return solid.IsManifoldSolid && solid.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
            solid.HasValidShellOrientation(allowCurvedProof: true, cancellationToken) ? solid : null;

        BrepVertexId AddVertex(Point3d point)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point) { Tolerance = limit });
            return id;
        }

        BrepEdgeId AddEdge(ICurve3d curve, BrepVertexId start, BrepVertexId end)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(new(curve, new(curve.DomainStart, curve.DomainEnd), start, end) { Tolerance = limit });
            return id;
        }

        static BSplineCurve2d IsoTrim(double u, ParameterInterval v) =>
            new(1, [new(u, v.Min), new(u, v.Max)], [v.Min, v.Min, v.Max, v.Max]);
    }

    // At the foot the normals agree and the intersection determinant vanishes.
    // Solve on the exact offsets, pin that end, then certify both complete lifts on
    // the independently fitted charts. Solving on the fits can open a spurious gap.
    private static BentLoftTrace? ReadLoftRingCrease(LoftRingOffset a, LoftRingOffset b, double va, double vb,
        bool atEnd, double limit, CancellationToken cancellationToken)
    {
        var stations = new Dictionary<double, BentLoftStation>();
        foreach (var count in new[] { 16, 32, 64, 128 })
        {
            var samples = new BentLoftStation[3 * count + 1];
            for (var i = 0; i < samples.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var u = (double)i / (samples.Length - 1);
                if (stations.TryGetValue(u, out samples[i]))
                    continue;
                if (!TrySolveLoftRingStation(a.Exact, b.Exact, va, vb, u, limit / 4096, out samples[i]))
                    return null;
                stations.Add(u, samples[i]);
            }
            var spatial = FitBentLoftTrace(samples, s => s.Spatial);
            var first = FitBentLoftTrace(samples, s => new(s.First.X, s.First.Y, 0));
            var second = FitBentLoftTrace(samples, s => new(s.Second.X, s.Second.Y, 0));
            if (Prove(first, a.Fit, va, atEnd, out var left) && Prove(second, b.Fit, vb, !atEnd, out var right))
                return new(spatial, first, second, Math.Max(left, right));

            bool Prove(BSplineCurve trim, BSplineSurface form, double seam, bool upper, out double bound)
            {
                bound = 0;
                var previous = -1d;
                foreach (var point in trim.ControlPoints)
                {
                    if (!(point.X > previous) || (upper ? point.Y < seam : point.Y > seam) ||
                        !form.ActiveSurfaceBounds.Contains(new Point2d(point.X, point.Y)))
                        return false;
                    previous = point.X;
                }
                for (var i = 0; i < count; i++)
                {
                    var range = new ParameterInterval((double)i / count, (double)(i + 1) / count);
                    // Reserve a quarter of the model tolerance for the certified offset fit.
                    if (!CurveGapQueries.TryBoundLiftGapInDomain(spatial, trim, form, form.ActiveSurfaceBounds,
                            range, limit / 2, cancellationToken, out var gap, usePolynomialPieces: true) || gap > limit / 2)
                        return false;
                    bound = Math.Max(bound, gap);
                }
                return true;
            }
        }
        return null;
    }

    private static bool TrySolveLoftRingStation(OffsetSurface3d first, OffsetSurface3d second,
        double va, double vb, double u, double acceptance, out BentLoftStation station)
    {
        var a = new Point2d(u, va);
        var b = new Point2d(u, vb);
        var firstDomain = ((BSplineSurface)first.Basis).ActiveSurfaceBounds;
        var secondDomain = ((BSplineSurface)second.Basis).ActiveSurfaceBounds;
        for (var step = 0; step < 24; step++)
        {
            var (p, _, x) = first.EvaluateWithDerivatives(a.X, a.Y);
            var (q, du, dv) = second.EvaluateWithDerivatives(b.X, b.Y);
            var difference = q.OffsetFrom(p);
            var gap = difference.Length;
            if (gap <= acceptance)
            {
                station = new(p.Midpoint(q), a, b);
                return true;
            }
            if (u == 0)
                break;
            var y = du.Scale(-1);
            var z = dv.Scale(-1);
            var determinant = x.Dot(y.Cross(z));
            if (determinant == 0 || !double.IsFinite(determinant))
                break;
            var dv0 = difference.Dot(y.Cross(z)) / determinant;
            var du1 = x.Dot(difference.Cross(z)) / determinant;
            var dv1 = x.Dot(y.Cross(difference)) / determinant;
            var advanced = false;
            for (var scale = 1d; scale >= 1d / 1024; scale *= .5)
            {
                var nextA = new Point2d(u, a.Y + dv0 * scale);
                var nextB = new Point2d(b.X + du1 * scale, b.Y + dv1 * scale);
                if (!firstDomain.Contains(nextA) || !secondDomain.Contains(nextB) ||
                    first.Evaluate(nextA.X, nextA.Y).OffsetFrom(second.Evaluate(nextB.X, nextB.Y)).Length >= gap)
                    continue;
                (a, b) = (nextA, nextB);
                advanced = true;
                break;
            }
            if (!advanced)
                break;
        }
        station = default;
        return false;
    }

    // The chord is straight in space. A straight UV interpolation can miss the long
    // patch by more than the model tolerance. Project its midpoint in the tangent
    // basis, then bound the resulting quadratic lift over the whole extended strip.
    private static BSplineCurve? LoftRingBridgeTrim(BSplineSurface form, Point3d from, Point3d to,
        LineSegment3d bridge, double limit, CancellationToken cancellationToken)
    {
        var mid = from.Midpoint(to);
        var (point, u, v) = form.EvaluateWithDerivatives(mid.X, mid.Y);
        var delta = bridge.Evaluate(.5).OffsetFrom(point);
        var normal = u.Cross(v);
        var denominator = normal.LengthSquared;
        if (!(denominator > 0 && double.IsFinite(denominator)))
            return null;
        var control = new Point3d(mid.X + 2 * delta.Dot(v.Cross(normal)) / denominator,
            mid.Y + 2 * delta.Dot(normal.Cross(u)) / denominator, 0);
        if (!(from.X < control.X && control.X < to.X) ||
            !form.ActiveSurfaceBounds.Contains(new Point2d(control.X, control.Y)))
            return null;
        var trim = new BSplineCurve(2, [from, control, to], [0, 0, 0, 1, 1, 1]);
        return CurveGapQueries.TryBoundLiftGapInDomain(bridge.ToBSplineCurve(), trim, form, form.ActiveSurfaceBounds,
            BentLoftClock, limit / 2, cancellationToken, out var gap, usePolynomialPieces: true) && gap <= limit / 2 ? trim : null;
    }
}
