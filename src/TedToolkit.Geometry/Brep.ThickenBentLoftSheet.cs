// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the displaced sheet intersection and rim construction in SolidCore's offset executive (#15513).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double BentLoftCollar = 2e-5;
    private const double BentLoftClockRoom = 2e-4;
    private static readonly ParameterInterval BentLoftClock = new(0, 1);

    private Brep? TryThickenBentLoftSheet(double thickness, double? tolerance, CancellationToken cancellationToken)
    {
        var reach = tolerance ?? (Tolerance > 0 ? Tolerance : DefaultTolerance);
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length, _shells.Length) != (2, 7, 6, 2, 1) ||
            !IsOrientedSheet || !(double.IsFinite(reach) && reach > 0 && reach >= Tolerance) ||
            !(thickness >= 2 * reach && thickness <= 1e6))
            return null;
        cancellationToken.ThrowIfCancellationRequested();

        try
        {
            var naturalFaces = _shells[0].AuthoredFaces;
            if (naturalFaces.Length is not (2 or 4) || naturalFaces[0].Face == naturalFaces[1].Face ||
                naturalFaces[0].IsReversed != naturalFaces[1].IsReversed ||
                (naturalFaces.Length == 4 &&
                    (naturalFaces[2] != (naturalFaces[0] with { IsReversed = !naturalFaces[0].IsReversed }) ||
                     naturalFaces[3] != (naturalFaces[1] with { IsReversed = !naturalFaces[1].IsReversed }))))
                return null;

            var charts = new SplineSheetSide[2][];
            for (var i = 0; i < charts.Length; i++)
            {
                var face = _faces[i];
                var form = face.NurbsForm;
                if (face.FirstSideIsReversed || face.Tolerance > reach || face.MassAttribute is not null ||
                    face.DraftedSurface is not null || face.ScrewSweepDefinition is not null ||
                    form is not { DegreeU: 1, DegreeV: 3, ControlPointCountU: 2, ControlPointCountV: 4 } ||
                    !form.Weights.IsEmpty || form.ActiveSurfaceBounds != new Bounds2d(0, 0, 1, 1) ||
                    face.ModeledDomain is { } modeled && modeled != form.ActiveSurfaceBounds)
                    return null;
                charts[i] = ReadSplineFaceSides(face);
            }

            BrepEdgeId? seamId = null;
            for (var i = 0; i < _edges.Length; i++)
            {
                var id = new BrepEdgeId(i);
                var uses = GetRadialEdgeUses(id);
                if (uses.Length == 1)
                    continue;
                if (uses.Length != 2 || uses[0].Face == uses[1].Face || seamId.HasValue)
                    return null;
                seamId = id;
            }
            if (seamId is not { } shared || _edges[shared.Index].Curve is not
                BSplineCurve { Degree: 1, IsClamped: true, ControlPoints.Length: 2, Weights.IsEmpty: true } seam ||
                !seam.ControlPoints[1].OffsetFrom(seam.ControlPoints[0]).TryGetLengthAndDirection(out var length, out var tangent) ||
                !(length > 8 * thickness))
                return null;

            // Index the two charts by their opposite seam sides, independently of face ID order.
            var faceIds = new int[2];
            var boundary = new List<BrepEdgeUse>(6);
            for (var i = 0; i < charts.Length; i++)
            {
                var side = charts[i].Single(item => item.Trim.Edge == shared);
                var offset = side.Side == SurfaceBoundarySides.MinimumV ? 0 : 1;
                if (side.Side is not (SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV) ||
                    side.Start != new Point3d(0, offset, 0) || side.End != new Point3d(1, offset, 0) ||
                    side.Trim.IsReversed != (offset == 1))
                    return null;
                faceIds[offset] = i;
                var form = _faces[i].NurbsForm;
                var fixedRow = offset == 0 ? 0 : 3;
                if (form.ControlPoints[fixedRow] != seam.ControlPoints[0] ||
                    form.ControlPoints[4 + fixedRow] != seam.ControlPoints[1])
                    return null;
                boundary.AddRange(GetLoop(_faces[i].Loops[0]).Edges.ToArray().Where(trim => trim.Edge != shared));
            }
            if (faceIds[0] == faceIds[1] || boundary.Count != 6 || boundary.Select(use => use.Edge).Distinct().Count() != 6 ||
                !TryGetFaceNormalAtUv(new(new(faceIds[0]), false), new(.5, 0), out var reference) ||
                !reference.Direction.Cross(tangent).TryNormalizeDirection(out var crossSeam))
                return null;

            var limit = Math.Min(reach, Tolerance > 0 ? Tolerance : reach);
            for (var end = 0; end <= 1; end++)
            {
                if (!TryGetFaceNormalAtUv(new(new(faceIds[0]), false), new(end, 0), out var a) ||
                    !TryGetFaceNormalAtUv(new(new(faceIds[1]), false), new(end, 1), out var b) ||
                    ((new RoundedVector3d(a.Direction) - new RoundedVector3d(b.Direction)).ScaledLength() +
                        a.ErrorBound + b.ErrorBound).High * thickness > limit / 16)
                    return null;
            }

            var fits = new BSplineSurface[2];
            var errors = new double[2];
            for (var side = 0; side < 2; side++)
            {
                var face = _faces[faceIds[side]];
                var form = face.NurbsForm;
                // A transverse projection of every V derivative must point across the seam. This is
                // a control-net sign test over both complete source Bezier rectangles.
                var transverse = new RoundedVector3d(crossSeam);
                for (var u = 0; u < 2; u++)
                for (var v = 0; v < 3; v++)
                {
                    var current = new RoundedVector3d(form.ControlPoints[u * 4 + v]);
                    var next = new RoundedVector3d(form.ControlPoints[u * 4 + v + 1]);
                    if ((next - current).Dot(transverse).Low <= thickness)
                        return null;
                }
                var extended = form.ContinueEndpointSpanTo(side == 0 ? -BentLoftCollar : 1 + BentLoftCollar,
                    SurfaceParameterAxis.V);
                if (extended.ActiveSurfaceBounds.U != BentLoftClock ||
                    extended.CheckOffsetRegularity(thickness, cancellationToken: cancellationToken).Status != SurfaceOffsetRegularity.Regular ||
                    !extended.TryFitNormalOffset(thickness, limit / 4, out var fit, out errors[side], cancellationToken) ||
                    fit.ActiveSurfaceBounds != extended.ActiveSurfaceBounds ||
                    !SurfaceIntersections.CertifyInjectiveProjection(fit, fit.ActiveSurfaceBounds, reference.Direction))
                    return null;
                fits[side] = fit;
            }

            var traces = ReadBentLoftSeam(fits[0], fits[1], errors, limit, cancellationToken);
            if (traces is not { } joined)
                return null;

            var vertices = (BrepVertex[])_vertices.Clone();
            var edges = (BrepEdge[])_edges.Clone();
            var loops = (BrepLoop[])_loops.Clone();
            var faces = (BrepFace[])_faces.Clone();
            var hasVertex = new bool[vertices.Length];
            var oldSeam = edges[shared.Index];
            if (!MoveEdge(shared, joined.Spatial, joined.Gap))
                return null;

            for (var side = 0; side < 2; side++)
            {
                var faceId = faceIds[side];
                var form = fits[side];
                var oldFace = _faces[faceId];
                var oldLoop = oldFace.Loops[0];
                var movedTrims = new BrepTrim[4];
                for (var i = 0; i < movedTrims.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var original = charts[faceId][i];
                    if (original.Trim.Edge is not { } id || _edges[id.Index] is not { Curve: BSplineCurve source } retained ||
                        retained.Interval != BentLoftClock || retained.Tolerance > reach || retained.CurveLabel is not null ||
                        original.Trim.ParameterCurve is not { DomainStart: 0, DomainEnd: 1 } heldTrim ||
                        ReadPolynomialSplineSheetTrim(heldTrim, BentLoftClock) is not { Degree: 1, ControlPoints.Length: 2 })
                        return null;
                    var map = new BSplineCurve(1, [original.Start, original.End], [0, 0, 1, 1]);
                    if (!CurveGapQueries.TryBoundLiftGapInDomain(source, map, oldFace.NurbsForm,
                            oldFace.NurbsForm.ActiveSurfaceBounds, BentLoftClock, limit / 4, cancellationToken,
                            out var originalGap, usePolynomialPieces: true) || originalGap > limit / 4)
                        return null;
                    if (id == shared)
                    {
                        movedTrims[i] = original.Trim with { ParameterCurve = side == 0 ? joined.First : joined.Second };
                        continue;
                    }

                    var section = original.FixedU ? form.CreateIsoCurveAtU(original.Start.X, BentLoftClock) :
                        form.CreateIsoCurveAtV(original.Start.Y, BentLoftClock);
                    if (original.FixedU ? original.Start.Y > original.End.Y : original.Start.X > original.End.X)
                        section = section.Reverse();
                    if (!CurveGapQueries.TryBoundLiftGapInDomain(section, map, form, form.ActiveSurfaceBounds, BentLoftClock,
                            limit / 4, cancellationToken, out var gap, usePolynomialPieces: true) || gap > limit / 4 ||
                        !MoveEdge(id, section, gap))
                        return null;
                    movedTrims[i] = original.Trim with { ParameterCurve = map };
                }
                loops[oldLoop.Index] = new(movedTrims);
                faces[faceId] = new BrepFace(form, oldFace.Loops.ToArray(), firstSideIsReversed: false,
                    modeledDomain: form.ActiveSurfaceBounds).WithTolerance(oldFace.Tolerance);
            }
            if (hasVertex.Any(assigned => !assigned) || edges[shared.Index].StartVertex != oldSeam.StartVertex ||
                edges[shared.Index].EndVertex != oldSeam.EndVertex)
                return null;
            var moved = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: reach);
            var paired = BrepStitcher.Compose([this, moved]);
            var solid = BuildOpenSheetWalls(this, moved, paired, boundary, reverseFirst: true, reach, cancellationToken);
            return solid.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid &&
                solid.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward ? solid : null;

            bool MoveEdge(BrepEdgeId id, BSplineCurve curve, double gap)
            {
                var old = edges[id.Index];
                if (old.StartVertex is not { } start || old.EndVertex is not { } end || start == end ||
                    old.Interval != BentLoftClock || curve is not { DomainStart: 0, DomainEnd: 1, IsClamped: true } ||
                    !MoveVertex(start, curve.ControlPoints[0]) || !MoveVertex(end, curve.ControlPoints[^1]))
                    return false;
                edges[id.Index] = old with { Curve = curve, Tolerance = Math.Max(old.Tolerance, gap) };
                return true;
            }

            bool MoveVertex(BrepVertexId id, Point3d point)
            {
                var old = vertices[id.Index];
                if (old.Tolerance > reach)
                    return false;
                if (!hasVertex[id.Index])
                {
                    hasVertex[id.Index] = true;
                    vertices[id.Index] = old with { Point = point };
                    return true;
                }
                var gap = (new RoundedVector3d(point) - new RoundedVector3d(old.Point)).ScaledLength().High;
                if (!(gap <= limit / 4))
                    return false;
                vertices[id.Index] = old with { Tolerance = Math.Max(old.Tolerance, gap) };
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static BentLoftTrace? ReadBentLoftSeam(BSplineSurface first, BSplineSurface second, double[] errors,
        double limit, CancellationToken cancellationToken)
    {
        var stations = new Dictionary<double, BentLoftStation>();
        foreach (var count in new[] { 16, 32, 64, 128 })
        {
            var samples = new BentLoftStation[3 * count + 1];
            for (var i = 0; i < samples.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var u = (double)i / (samples.Length - 1);
                if (!stations.TryGetValue(u, out samples[i]))
                {
                    if (!TryReadBentLoftStation(first, second, u, limit / 64, out samples[i]))
                        return null;
                    stations.Add(u, samples[i]);
                }
            }
            var spatial = FitBentLoftTrace(samples, sample => sample.Spatial);
            var a = FitBentLoftTrace(samples, sample => new(sample.First.X, sample.First.Y, 0));
            var b = FitBentLoftTrace(samples, sample => new(sample.Second.X, sample.Second.Y, 0));
            if (Prove(a, first, errors[0], lower: true, out var firstGap) &&
                Prove(b, second, errors[1], lower: false, out var secondGap))
                return new(spatial, a, b, Math.Max(firstGap, secondGap));

            bool Prove(BSplineCurve trim, BSplineSurface form, double fitError, bool lower, out double upper)
            {
                upper = 0;
                var previous = -1d;
                foreach (var control in trim.ControlPoints)
                {
                    if (!(control.X > previous) || (lower ? control.Y > 0 : control.Y < 1) ||
                        !form.ActiveSurfaceBounds.Contains(new Point2d(control.X, control.Y)))
                        return false;
                    previous = control.X;
                }
                for (var i = 0; i < 8; i++)
                {
                    var range = new ParameterInterval(i / 8d, (i + 1) / 8d);
                    if (!CurveGapQueries.TryBoundLiftGapInDomain(spatial, trim, form, form.ActiveSurfaceBounds,
                            range, limit / 4, cancellationToken, out var gap, usePolynomialPieces: true) || gap > limit / 4)
                        return false;
                    upper = Math.Max(upper, gap);
                }
                return ((RoundedInterval)fitError).TightAdd(upper).High <= limit / 2;
            }
        }
        return null;
    }

    private static bool TryReadBentLoftStation(BSplineSurface first, BSplineSurface second, double u, double acceptance,
        out BentLoftStation station)
    {
        var firstUv = new Point2d(u, 0);
        var secondUv = new Point2d(u, 1);
        for (var step = 0; step < 24; step++)
        {
            var (a, _, aV) = first.EvaluateWithDerivatives(firstUv.X, firstUv.Y);
            var (b, bU, bV) = second.EvaluateWithDerivatives(secondUv.X, secondUv.Y);
            var difference = b.OffsetFrom(a);
            var gap = difference.Length;
            if (gap < acceptance / 32 || (step == 23 || u is 0 or 1) && gap <= acceptance)
            {
                station = new(a.Midpoint(b), firstUv, secondUv);
                return true;
            }
            // The angle can vanish at either held endpoint. Both U endpoints must remain on their outer rails.
            if (u is 0 or 1)
                break;
            var y = bU.Scale(-1);
            var z = bV.Scale(-1);
            var determinant = aV.Dot(y.Cross(z));
            if (!double.IsFinite(determinant) || determinant == 0)
                break;
            var dv0 = difference.Dot(y.Cross(z)) / determinant;
            var du1 = aV.Dot(difference.Cross(z)) / determinant;
            var dv1 = aV.Dot(y.Cross(difference)) / determinant;
            var advanced = false;
            for (var scale = 1d; scale >= 1d / 1024; scale *= .5)
            {
                var trialFirst = new Point2d(u, firstUv.Y + scale * dv0);
                var trialSecond = new Point2d(secondUv.X + scale * du1, secondUv.Y + scale * dv1);
                if (Math.Abs(trialSecond.X - u) > BentLoftClockRoom ||
                    Math.Abs(trialFirst.Y) > BentLoftCollar || Math.Abs(trialSecond.Y - 1) > BentLoftCollar + 1e-15 ||
                    !first.ActiveSurfaceBounds.Contains(trialFirst) || !second.ActiveSurfaceBounds.Contains(trialSecond) ||
                    first.Evaluate(trialFirst.X, trialFirst.Y).OffsetFrom(second.Evaluate(trialSecond.X, trialSecond.Y)).Length >= gap)
                    continue;
                (firstUv, secondUv) = (trialFirst, trialSecond);
                advanced = true;
                break;
            }
            if (!advanced)
            {
                if (gap > acceptance)
                    break;
                station = new(a.Midpoint(b), firstUv, secondUv);
                return true;
            }
        }
        station = default;
        return false;
    }

    private static BSplineCurve FitBentLoftTrace(BentLoftStation[] samples, Func<BentLoftStation, Point3d> select)
    {
        var control = new Point3d[samples.Length];
        var count = (samples.Length - 1) / 3;
        var knots = new List<double>(control.Length + 4) { 0 };
        for (var span = 0; span < count; span++)
        {
            var i = 3 * span;
            var a = select(samples[i]);
            var b = select(samples[i + 3]);
            var end = b.OffsetFrom(a);
            var left = select(samples[i + 1]).OffsetFrom(a).Scale(27).Subtract(end);
            var right = select(samples[i + 2]).OffsetFrom(a).Scale(27).Subtract(end.Scale(8));
            control[i] = a;
            control[i + 1] = a.Along(left.Scale(2).Subtract(right), 1d / 18);
            control[i + 2] = a.Along(right.Scale(2).Subtract(left), 1d / 18);
            control[i + 3] = b;
            knots.Add(i / (3d * count));
            knots.Add(i / (3d * count));
            knots.Add(i / (3d * count));
        }
        knots.AddRange([1, 1, 1, 1]);
        return new(3, control, knots.ToArray());
    }

    private readonly record struct BentLoftStation(Point3d Spatial, Point2d First, Point2d Second);
    private readonly record struct BentLoftTrace(BSplineCurve Spatial, BSplineCurve First, BSplineCurve Second, double Gap);
}
