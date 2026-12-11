// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Retains the original rotational sweep charts at the four intersections of SolidCore #19724.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record ShortRibOrbit(double RibV, double FrustumV, BSplineCurve Model, BSplineCurve OnFrustum);
    private sealed record ShortRibEnd(BSplineCurve Chord, BSplineCurve OnFrustum, BSplineCurve OnEnd);

    internal static Brep? TryUnionShortRibFrustum(Brep first, Brep second, double tolerance, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var (stock, rib) = first._faces.Length == 3 ? (first, second) : (second, first);
        if ((stock._faces.Length, stock._edges.Length, stock._vertices.Length, stock._loops.Length) != (3, 3, 2, 3) ||
            (rib._faces.Length, rib._edges.Length, rib._vertices.Length, rib._loops.Length) != (5, 9, 6, 5) ||
            !(tolerance > 0 && double.IsFinite(tolerance)) || !Original(stock) || !Original(rib))
            return null;

        try
        {
            var wall = stock._faces[1].Surface;
            var sides = new[] { rib._faces[1].Surface, rib._faces[2].Surface, rib._faces[3].Surface };
            if (wall is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 9, ControlPointCountV: 2 } ||
                wall.RecognizeAnalyticSupport(tolerance) is not ConeSurface3d ||
                sides.Any(side => side is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 3, ControlPointCountV: 2 } ||
                    side.ActiveSurfaceBounds != wall.ActiveSurfaceBounds || side.RecognizeAnalyticSupport(tolerance) is not ConeSurface3d) ||
                wall.ActiveSurfaceBounds != new Bounds2d(new ParameterInterval(0, 1), new ParameterInterval(0, 1)) ||
                !AffineSurfaceChart.TryCreate(stock._faces[0].Surface, out _) || !AffineSurfaceChart.TryCreate(stock._faces[2].Surface, out _) ||
                !AffineSurfaceChart.TryCreate(rib._faces[0].Surface, out var cap0) || !AffineSurfaceChart.TryCreate(rib._faces[4].Surface, out var cap1))
                return null;
            // The two original sweeps use the positive X axis. Recover the meridian from the
            // frustum's two radial controls and certify its implicit on every angular knot span.
            var p = wall.Evaluate(0, 0);
            var q = wall.Evaluate(0, 1);
            if (!(p.Y == 0 && q.Y == 0 && p.Z < 0 && q.Z < p.Z && p.X < q.X) ||
                !(wall.Evaluate(.25, 0).Y > 0 && Math.Abs(wall.Evaluate(.25, 0).Z) < tolerance / 64) ||
                !wall.KnotsU.SequenceEqual([0d, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1]) ||
                !ShortRibSourceTopology(stock, rib))
                return null;
            var slope = (p.Z - q.Z) / (q.X - p.X);
            var reach = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(1024) * Math.Max(1, Math.Max(p.MaximumMagnitude, q.MaximumMagnitude)));
            var proofTolerance = Math.Min(1e-8, tolerance);
            if (!(reach > 0 && reach < proofTolerance / 8) ||
                !MeridianRows(wall, p.X, q.X, reach, inside: false) ||
                sides.Any(side => !MeridianRows(side, p.X, q.X, reach, inside: true)))
                return null;
            var sourceError = 0d;
            foreach (var u in new[] { 0d, .25d, .5d, .75d })
            {
                var piece = wall.Extract(new Bounds2d(new ParameterInterval(u, u + .25), wall.ActiveSurfaceBounds.V));
                if (piece is not { DegreeU: 2, DegreeV: 1, ControlPointCountU: 3, ControlPointCountV: 2 })
                    return null;
                sourceError = Math.Max(sourceError, RadialImplicit(piece, p, slope).Magnitude);
            }
            var a = RadialImplicit(sides[0].CreateIsoCurveAtV(0), p, slope);
            var b = RadialImplicit(sides[0].CreateIsoCurveAtV(1), p, slope);
            var c = RadialImplicit(sides[1].CreateIsoCurveAtV(1), p, slope);
            if (!(a.High < -sourceError && b.Low > sourceError && c.High < -sourceError) ||
                !(RadialImplicit(sides[1].CreateIsoCurveAtV(0), p, slope).Low > sourceError) ||
                !(RadialImplicit(sides[2].CreateIsoCurveAtV(0), p, slope).High < -sourceError &&
                    RadialImplicit(sides[2].CreateIsoCurveAtV(1), p, slope).High < -sourceError))
                return null;
            // Each generator is affine and the cone radius is positive. The return side
            // stays inside by convexity. Each other generator crosses exactly once.
            if (!stock.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !rib.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !stock.CheckOutwardSolid(cancellationToken: token).IsOutward || !rib.CheckOutwardSolid(cancellationToken: token).IsOutward ||
                !TryShortRibOrbit(wall, sides[0], p, q, slope, true, proofTolerance, token, out var root0) ||
                !TryShortRibOrbit(wall, sides[1], p, q, slope, false, proofTolerance, token, out var root1) ||
                !(root0.FrustumV < root1.FrustumV) ||
                !TryShortRibChord(wall, rib._faces[0].Surface, cap0, root0, root1, 0, proofTolerance, token, out var end0) ||
                !TryShortRibChord(wall, rib._faces[4].Surface, cap1, root0, root1, 1, proofTolerance, token, out var end1))
                return null;
            return stock.AssembleShortRib(rib, root0, root1, end0, end1, tolerance, proofTolerance, reach, token);
        }
        catch (Exception ex) when (ex is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        static bool Original(Brep body) => body._regions.Length == 2 && body._shells.Length == 2 &&
            body._shells.All(shell => shell.Faces.Length == body._faces.Length && shell.Vertex is null && shell.WireEdges.IsEmpty) &&
            body._regions.All(region => region.Shells.Length == 1) && body.GetMaterialCensus() == (1, 0) &&
            body._faces.All(face => face is { Loops.Length: 1, MassAttribute: null, ProceduralBlend: null, ProceduralSweep: null,
                DraftedSurface: null, OffsetDefinition: null, NativeScrewProvenance: null, FirstSideIsReversed: false }) &&
            body._edges.All(edge => edge is { MassAttribute: null, Curve: BSplineCurve } && edge.Interval.HasSameBounds(0, 1)) &&
            body._vertices.All(vertex => vertex.MassAttribute is null);

        static bool MeridianRows(BSplineSurface surface, double low, double high, double margin, bool inside)
        {
            // Constant axial coordinates around each sweep orbit. The two V rows have
            // the same homogeneous weights so every generator is affine in the old V.
            var points = surface.ControlPoints;
            var weights = surface.Weights;
            for (var k = 0; k < points.Length; k += 2)
            {
                if (weights.IsEmpty || weights[k] != weights[k + 1] || Math.Abs(points[k].X - points[0].X) > margin ||
                    Math.Abs(points[k + 1].X - points[1].X) > margin)
                    return false;
                if (inside && !(low + margin < Math.Min(points[k].X, points[k + 1].X) &&
                    Math.Max(points[k].X, points[k + 1].X) < high - margin && points[k].Y > margin && points[k + 1].Y > margin))
                    return false;
            }
            return true;
        }
    }

    private static bool ShortRibSourceTopology(Brep stock, Brep rib)
    {
        // The directed slots are the two caps and the source sweep's generator order.
        // Guard the incidences before referring to the original IDs during clipping.
        return stock.TryReadRevolvedWedgeRectangle(new(1), true, out var outer) &&
            outer == new RevolvedWedgeRectangle(new(0), new(0), new(1), new(2)) &&
            rib.TryReadRevolvedWedgeRectangle(new(1), false, out var a) && a == new RevolvedWedgeRectangle(new(0), new(3), new(6), new(7)) &&
            rib.TryReadRevolvedWedgeRectangle(new(2), false, out var b) && b == new RevolvedWedgeRectangle(new(1), new(4), new(7), new(8)) &&
            rib.TryReadRevolvedWedgeRectangle(new(3), false, out var c) && c == new RevolvedWedgeRectangle(new(2), new(5), new(8), new(6)) &&
            Loop(stock, 0, [-2]) && Loop(stock, 1, [2, 1, -3, -1]) && Loop(stock, 2, [3]) &&
            Loop(rib, 0, [1, 2, 3]) && Loop(rib, 1, [7, 4, -8, -1]) && Loop(rib, 2, [8, 5, -9, -2]) &&
            Loop(rib, 3, [9, 6, -7, -3]) && Loop(rib, 4, [-6, -5, -4]) &&
            rib._edges.Select(edge => (edge.StartVertex?.Index, edge.EndVertex?.Index)).SequenceEqual(
                new (int?, int?)[] { (0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5) });

        static bool Loop(Brep body, int id, ReadOnlySpan<int> signed)
        {
            if (body._faces[id].Loops[0].Index != id || body._loops[id].TrimCount != signed.Length)
                return false;
            for (var i = 0; i < signed.Length; i++)
            {
                var trim = body._loops[id].GetTrim(i);
                if (trim.Edge?.Index != Math.Abs(signed[i]) - 1 || trim.IsReversed != (signed[i] < 0) ||
                    trim.ParameterCurve is null || !body.GetEdge(trim.Edge.Value).Interval.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd))
                    return false;
            }
            return true;
        }
    }

    // Bound every Bernstein coefficient of Y² + Z² − R(X)² on a positive-weight
    // biquadratic/linear patch or quadratic circular row, including cancellation.
    private static RoundedInterval RadialImplicit(BSplineSurface form, Point3d basePoint, double slope) =>
        RadialImplicit(form.ControlPoints, form.Weights, 2, 1, basePoint, slope);

    private static RoundedInterval RadialImplicit(BSplineCurve curve, Point3d basePoint, double slope) =>
        RadialImplicit(curve.ControlPoints, curve.Weights, 2, 0, basePoint, slope);

    private static RoundedInterval RadialImplicit(ReadOnlySpan<Point3d> controls, ReadOnlySpan<double> weights, int du, int dv,
        Point3d basePoint, double slope)
    {
        var result = RoundedInterval.Whole;
        var divisor = new RoundedInterval(weights.IsEmpty ? 1 : weights.ToArray().Min(), weights.IsEmpty ? 1 : weights.ToArray().Max()).Square();
        for (var ku = 0; ku <= 2 * du; ku++)
        for (var kv = 0; kv <= 2 * dv; kv++)
        {
            RoundedInterval sum = default;
            for (var i = Math.Max(0, ku - du); i <= Math.Min(du, ku); i++)
            for (var j = Math.Max(0, kv - dv); j <= Math.Min(dv, kv); j++)
            {
                var n = i * (dv + 1) + j;
                var m = (ku - i) * (dv + 1) + kv - j;
                var x = controls[n];
                var y = controls[m];
                var rx = (RoundedInterval)(-basePoint.Z) + ((RoundedInterval)x.X - basePoint.X) * slope;
                var ry = (RoundedInterval)(-basePoint.Z) + ((RoundedInterval)y.X - basePoint.X) * slope;
                var term = (RoundedInterval)x.Y * y.Y + (RoundedInterval)x.Z * y.Z - rx * ry;
                var coefficient = (RoundedInterval)(Choose(du, i) * Choose(du, ku - i) * Choose(dv, j) * Choose(dv, kv - j)) /
                    (Choose(2 * du, ku) * Choose(2 * dv, kv));
                sum += coefficient * term * (weights.IsEmpty ? 1 : weights[n]) * (weights.IsEmpty ? 1 : weights[m]);
            }
            var cell = sum / divisor;
            result = ku == 0 && kv == 0 ? cell : result.Hull(cell);
        }
        return result;

        static int Choose(int n, int k) => k == 0 || k == n ? 1 : n == 4 && k == 2 ? 6 : n;
    }

    private static bool TryShortRibOrbit(BSplineSurface wall, BSplineSurface side, Point3d p, Point3d q, double slope,
        bool startInside, double tolerance, CancellationToken token, [NotNullWhen(true)] out ShortRibOrbit? orbit)
    {
        orbit = null;
        var lo = 0d;
        var hi = 1d;
        for (var i = 0; i < 56; i++)
        {
            var at = double.Lerp(lo, hi, .5);
            var point = side.Evaluate(0, at);
            var r = Math.FusedMultiplyAdd(slope, point.X - p.X, -p.Z);
            if ((double.Hypot(point.Y, point.Z) < r) == startInside)
                lo = at;
            else
                hi = at;
        }
        var v = double.Lerp(lo, hi, .5);
        if (!(v > 0 && v < 1))
            return false;
        var model = side.CreateIsoCurveAtV(v);
        var frustumV = (model.Evaluate(0).X - p.X) / (q.X - p.X);
        if (!(frustumV is > 0 and < 1))
            return false;
        var start = model.Evaluate(0);
        var finish = model.Evaluate(1);
        if (!(start.Y > 0 && finish.Y > 0 && start.Z < 0 && finish.Z > 0) ||
            model.ControlPoints.Length != 3 || !(model.ControlPoints[0].Z < model.ControlPoints[1].Z && model.ControlPoints[1].Z < model.ControlPoints[2].Z))
            return false;
        lo = 0; hi = 1;
        for (var i = 0; i < 56; i++)
        {
            var t = double.Lerp(lo, hi, .5);
            if (model.Evaluate(t).Z < 0) lo = t; else hi = t;
        }
        var turn = double.Lerp(lo, hi, .5);
        BSplineCurve? joined = null;
        const int pieces = 8;
        for (var i = 0; i < 2 * pieces; i++)
        {
            token.ThrowIfCancellationRequested();
            var range = new ParameterInterval(Clock(i), Clock(i + 1));
            var times = new double[5];
            var points = new Point3d[5];
            for (var j = 0; j < 5; j++)
            {
                var t = times[j] = range.Evaluate(j / 4d);
                points[j] = new(t == turn ? .25 : ShortRibAngularStation(wall, model.Evaluate(t), frustumV), frustumV, 0);
            }
            var fitted = BSplineCurve.Interpolate(points, times, 4);
            var onSide = new LineSegment3d(new(range.Min, v, 0), new(range.Max, v, 0)).ToBSplineCurve().Reparameterize(range);
            if (!BoundShortRibLift(model, fitted, wall, range, tolerance, token) || !BoundShortRibLift(model, onSide, side, range, tolerance, token))
                return false;
            joined = joined is null ? fitted : BSplineCurve.JoinExtension(joined, fitted);
        }
        orbit = new(v, frustumV, model, joined!);
        return true;

        double Clock(int i) => i <= pieces ? turn * i / pieces : turn + (1 - turn) * (i - pieces) / pieces;
    }

    private static double ShortRibAngularStation(BSplineSurface wall, Point3d point, double v)
    {
        var lo = 0d;
        var hi = .5;
        for (var i = 0; i < 56; i++)
        {
            var u = double.Lerp(lo, hi, .5);
            var trial = wall.Evaluate(u, v);
            if (point.Y * trial.Z - point.Z * trial.Y < 0) lo = u; else hi = u;
        }
        return double.Lerp(lo, hi, .5);
    }

    private static bool TryShortRibChord(BSplineSurface wall, BSplineSurface face, AffineSurfaceChart cap, ShortRibOrbit a,
        ShortRibOrbit b, double t, double tolerance, CancellationToken token, [NotNullWhen(true)] out ShortRibEnd? end)
    {
        end = null;
        // The cap loop's directed closing edge runs from the second side back to the first.
        var first = b.Model.Evaluate(t);
        var last = a.Model.Evaluate(t);
        var chord = new LineSegment3d(first, last).ToBSplineCurve();
        var onFrustum = new LineSegment3d(b.OnFrustum.Evaluate(t), a.OnFrustum.Evaluate(t)).ToBSplineCurve();
        var x = cap.ParametersOf(first);
        var y = cap.ParametersOf(last);
        var onEnd = new LineSegment3d(new(x.X, x.Y, 0), new(y.X, y.Y, 0)).ToBSplineCurve();
        var unit = new ParameterInterval(0, 1);
        if (!BoundShortRibLift(chord, onFrustum, wall, unit, tolerance, token) || !BoundShortRibLift(chord, onEnd, face, unit, tolerance, token))
            return false;
        end = new(chord, onFrustum, onEnd);
        return true;
    }

    private static bool BoundShortRibLift(BSplineCurve curve, BSplineCurve uv, BSplineSurface face, ParameterInterval range,
        double tolerance, CancellationToken token) =>
        CurveGapQueries.TryBoundLiftGapInDomain(curve, uv, face, face.ActiveSurfaceBounds, range, tolerance, token, out var gap,
            allowPolynomialTaylor: true, usePolynomialPieces: true) && gap <= tolerance;

    private Brep? AssembleShortRib(Brep rib, ShortRibOrbit first, ShortRibOrbit second, ShortRibEnd low,
        ShortRibEnd high, double tolerance, double proofTolerance, double roundoff, CancellationToken token)
    {
        var unit = new ParameterInterval(0, 1);
        BrepVertex[] vertices = [.. _vertices, .. rib._vertices];
        vertices[2] = new(first.Model.Evaluate(0));
        vertices[4] = new(second.Model.Evaluate(0));
        vertices[5] = new(first.Model.Evaluate(1));
        vertices[7] = new(second.Model.Evaluate(1));
        var edges = new BrepEdge[12];
        _edges.CopyTo(edges, 0);
        for (var i = 0; i < rib._edges.Length; i++)
        {
            var old = rib._edges[i];
            var start = new BrepVertexId(2 + old.StartVertex!.Value.Index);
            var end = new BrepVertexId(2 + old.EndVertex!.Value.Index);
            edges[3 + i] = i switch
            {
                0 or 3 => old with { StartVertex = start, EndVertex = end, Interval = new(first.RibV, 1) },
                1 or 4 => old with { StartVertex = start, EndVertex = end, Interval = new(0, second.RibV) },
                2 => new(low.Chord, unit, start, end),
                5 => new(high.Chord, unit, start, end),
                6 => new(first.Model, unit, start, end),
                8 => new(second.Model, unit, start, end),
                _ => old with { StartVertex = start, EndVertex = end },
            };
        }

        // Append the inner loop to the old cone in its original chart. It runs clockwise
        // around the opening while the four retained rib boundaries run in the opposite sense.
        var coneLoop = new BrepLoopId(3);
        var loops = new List<BrepLoop>(_loops)
        {
            new(new BrepTrim[] { Use(2, low.OnFrustum, true), Use(8, second.OnFrustum, false), Use(5, high.OnFrustum, false),
                Use(6, first.OnFrustum, true) }),
        };
        var faces = new List<BrepFace>(_faces);
        faces[1] = _faces[1].WithLoops([_faces[1].Loops[0], coneLoop]);
        var map = new Dictionary<BrepFaceId, BrepFaceId>();
        foreach (var index in new[] { 0, 1, 2, 4 })
        {
            token.ThrowIfCancellationRequested();
            var loop = rib._loops[index];
            var trims = new BrepTrim[loop.TrimCount];
            for (var slot = 0; slot < trims.Length; slot++)
            {
                var original = loop.GetTrim(slot);
                var i = original.Edge!.Value.Index;
                if (i is 0 or 1 or 3 or 4)
                {
                    var retained = edges[3 + i];
                    var basis = original.ParameterCurve is LineSegment3d line ? line.ToBSplineCurve() : original.ParameterCurve as BSplineCurve;
                    if (basis is null || retained.Curve is not BSplineCurve carrier ||
                        !BoundShortRibLift(carrier, basis, rib._faces[index].Surface, retained.Interval, proofTolerance, token))
                        return null;
                }
                ICurve3d uv = i switch
                {
                    2 => low.OnEnd,
                    5 => high.OnEnd,
                    6 => new LineSegment3d(new(0, first.RibV, 0), new(1, first.RibV, 0)),
                    8 => new LineSegment3d(new(0, second.RibV, 0), new(1, second.RibV, 0)),
                    7 => original.ParameterCurve,
                    _ => new BoundedUvCurve(original.ParameterCurve, edges[3 + i].Interval),
                };
                trims[slot] = Use(i, uv, original.IsReversed);
            }
            map.Add(new(index), new(faces.Count));
            faces.Add(rib._faces[index].WithLoops([new(loops.Count)]));
            loops.Add(new(trims));
        }
        var shells = new BrepShell[_shells.Length];
        for (var i = 0; i < shells.Length; i++)
        {
            var old = _shells[i];
            var donor = rib._shells.Single(shell => rib._regions[shell.Region.Index].IsVoid == _regions[old.Region.Index].IsVoid);
            var extra = donor.Faces.ToArray().Where(use => map.ContainsKey(use.Face)).Select(use => use with { Face = map[use.Face] });
            shells[i] = new(old.Region, [.. old.Faces, .. extra]);
        }
        // The frustum's original three edges keep every authored half-edge occurrence.
        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < _edges.Length; i++)
            radial[i] = GetAuthoredRadialUses(i);
        var joined = new Brep(vertices, edges, [.. loops], [.. faces], shells, _regions, radial, tolerance: tolerance)
            .ReanchorAuthoredRadialUses(token);
        BrepVertexId[] contacts = [new(2), new(4), new(5), new(7)];
        if (!ExactRoundBuilder.TryCoverTaperedWedgeRoundoff(joined, contacts, roundoff, out var covered))
            return null;
        joined = new Brep(covered, edges, [.. loops], [.. faces], shells, _regions, joined._authoredRadialUses, tolerance: tolerance);
        return joined.IsManifoldSolid && joined.GetMaterialCensus() == (1, 0) &&
            joined.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid &&
            joined.CheckOutwardSolid(cancellationToken: token).IsOutward ? joined : null;

        static BrepTrim Use(int prior, ICurve3d uv, bool reversed) => new(new BrepEdgeId(3 + prior), null, reversed, uv);
    }
}
