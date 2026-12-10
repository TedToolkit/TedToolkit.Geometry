// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts removing the old seam and joining its split edges in topology/brep/seam_turn.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? OpenInterruptedBandSeam(BrepFaceId wall, BSplineSurface chart, bool swapped,
        CancellationToken cancellationToken, out BrepVertexId[] breaks)
    {
        breaks = [];
        var face = GetFace(wall);
        var loopId = face.Loops[0];
        var loop = GetLoop(loopId);
        var oldSeams = new HashSet<BrepEdgeId>();
        foreach (var use in loop.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var radial = GetRadialEdgeUses(use.Edge);
            if (radial.Length == 2 && radial[0].Face == wall && radial[1].Face == wall)
                oldSeams.Add(use.Edge);
        }
        if (oldSeams.Count <= 1)
            return this;

        var domain = chart.ActiveSurfaceBounds;
        var angularSlack = 1e-11 * domain.Width;
        var axialSlack = 1e-11 * domain.Height;
        if (!ReadBandHoleTrims(loop, swapped, out var trims, out _))
            return null;
        var lower = new List<(double Parameter, BrepTrim Trim)>();
        var upper = new List<(double Parameter, BrepTrim Trim)>();
        var loose = new Dictionary<BrepVertexId, BrepTrim>();
        var affected = new HashSet<BrepVertexId>();
        foreach (var trim in trims)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = trim.Edge!.Value;
            var spline = (BSplineCurve)trim.ParameterCurve;
            var (au, av) = ReadCoordinates(spline.Evaluate(spline.DomainStart));
            var (bu, bv) = ReadCoordinates(spline.Evaluate(spline.DomainEnd, SplineKnotSide.Left));
            if (oldSeams.Contains(id))
            {
                var edge = GetEdge(id);
                if (!IsAffineBooleanEdge(spline) || Math.Abs(au - bu) > angularSlack ||
                    Math.Min(Math.Abs(au - domain.U.Min), Math.Abs(au - domain.U.Max)) > angularSlack ||
                    edge.MassAttribute.HasValue || edge.CurveLabel is not null ||
                    edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    return null;
                affected.Add(start);
                affected.Add(end);
                continue;
            }
            var row = At(av, bv, domain.V.Min) ? lower : At(av, bv, domain.V.Max) ? upper : null;
            if (row is null)
            {
                if (StartOfBandTrim(trim) is not { } start || !loose.TryAdd(start, trim))
                    return null;
            }
            else
                row.Add((Math.Min(au, bu), swapped ? trim with { IsReversed = !trim.IsReversed } : trim));
        }
        if (lower.Count == 0 || upper.Count == 0 || loose.Count == 0)
            return null;
        lower.Sort((a, b) => a.Parameter.CompareTo(b.Parameter));
        upper.Sort((a, b) => b.Parameter.CompareTo(a.Parameter));
        if (StartOfBandTrim(lower[0].Trim) is not { } bottom || EndOfBandTrim(lower[^1].Trim) != bottom ||
            StartOfBandTrim(upper[0].Trim) is not { } top || EndOfBandTrim(upper[^1].Trim) != top ||
            !affected.Remove(bottom) || !affected.Remove(top))
            return null;

        var edgeId = new BrepEdgeId(_edges.Length);
        var seam = chart.CreateIsoCurveAtU(domain.U.Min);
        var outer = new List<BrepTrim>(lower.Count + upper.Count + 2);
        outer.AddRange(lower.Select(item => item.Trim));
        outer.Add(SeamUse(domain.U.Max, false));
        outer.AddRange(upper.Select(item => item.Trim));
        outer.Add(SeamUse(domain.U.Min, true));
        if (swapped)
        {
            outer.Reverse();
            for (var i = 0; i < outer.Count; i++)
                outer[i] = outer[i] with { IsReversed = !outer[i].IsReversed };
        }
        var loops = _loops.ToList();
        loops[loopId.Index] = new(outer.ToArray());
        var inner = face.Loops.ToArray().ToList();
        var period = swapped ? new Vector2d(0, domain.Width) : new Vector2d(domain.Width, 0);
        var resolution = FaceUvRegion.ReadResolution(swapped ? domain.Transpose() : domain);
        while (loose.Count != 0)
        {
            var seed = loose.First().Key;
            var now = seed;
            var path = new List<BrepTrim>();
            do
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!loose.Remove(now, out var trim) || EndOfBandTrim(trim) is not { } end)
                    return null;
                path.Add(trim);
                now = end;
            } while (now != seed);
            if (!TryLiftPeriodicLoop(new(path.ToArray()), period, resolution, out var lifted, out _, cancellationToken))
                return null;
            inner.Add(new(loops.Count));
            loops.Add(lifted);
        }
        var faces = _faces.ToArray();
        faces[wall.Index] = face.WithLoops([.. inner]);
        var radialOrder = new BrepEdgeUseReference[]?[_edges.Length + 1];
        for (var i = 0; i < _edges.Length; i++)
            if (GetAuthoredRadialUses(i) is { } uses && !uses.Any(use => use.Face == wall))
                radialOrder[i] = uses;
        var staged = new Brep(_vertices, [.. _edges, new(seam, domain.V, bottom, top)], [.. loops], faces, _shells, _regions,
            radialOrder, tolerance: Tolerance);
        var result = BrepStitcher.KeepFaces(staged, Enumerable.Repeat(true, faces.Length).ToArray(),
            out _, out var map, keepRadialOrder: true);
        breaks = [.. affected.Where(map.ContainsKey).Select(id => map[id])];
        return result;

        bool At(double a, double b, double end) => Math.Abs(a - end) <= axialSlack && Math.Abs(b - end) <= axialSlack;
        (double U, double V) ReadCoordinates(Point3d point) => swapped ? (point.Y, point.X) : (point.X, point.Y);

        BrepTrim SeamUse(double u, bool reversed)
        {
            var first = swapped ? new Point3d(domain.V.Min, u, 0) : new(u, domain.V.Min, 0);
            var last = swapped ? new Point3d(domain.V.Max, u, 0) : new(u, domain.V.Max, 0);
            return new(edgeId, null, reversed, new LineSegment3d(first, last).ToBSplineCurve().Reparameterize(domain.V));
        }
    }

    private static Brep CleanBandSeamBreaks(Brep body, BrepVertexId[] breaks, IReadOnlyDictionary<BrepVertexId, BrepVertexId> map,
        CancellationToken cancellationToken, bool joinSharedRim = false, BrepFaceId? splineRim = null, BrepFaceId? conicalRim = null)
    {
        var remaining = breaks.Where(map.ContainsKey).Select(id => (BrepVertexId?)map[id]).ToArray();
        for (var i = 0; i < remaining.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (remaining[i] is not { } vertex ||
                body.TryJoinAtVertex(vertex, [], joinPlanarSplineEdges: false, cancellationToken,
                    reuseSplitTrims: true, joinSharedCylinderRim: joinSharedRim,
                    joinSharedSplineRim: splineRim, joinSharedConicalRim: conicalRim) is not { HasExactLineage: true } edit)
                continue;
            for (var j = i + 1; j < remaining.Length; j++)
                if (remaining[j] is { } next)
                    remaining[j] = edit.Vertices.TryGetValue(next, out var retained) ? retained : null;
            body = edit.Body;
        }
        return body;
    }

    private static bool SameSplitSpline(ICurve3d first, ICurve3d second) =>
        first is BSplineCurve a && second is BSplineCurve b && a.Degree == b.Degree &&
        a.ControlPoints.SequenceEqual(b.ControlPoints) && a.Knots.SequenceEqual(b.Knots) && a.Weights.SequenceEqual(b.Weights);

    private static BSplineCurve? JoinSplitEdgeTrims(BrepFace face, BrepEdge joined, BrepTrim first, BrepEdge a,
        BrepTrim second, BrepEdge b)
    {
        if (a.Interval.Min > b.Interval.Min)
            (first, a, second, b) = (second, b, first, a);
        if (a.Interval.Max != b.Interval.Min || joined.Interval != new ParameterInterval(a.Interval.Min, b.Interval.Max) ||
            !(Equals(joined.Curve, a.Curve) || SameSplitSpline(joined.Curve, a.Curve)) ||
            !(Equals(joined.Curve, b.Curve) || SameSplitSpline(joined.Curve, b.Curve)))
            return null;
        if (Read(first, a.Interval) is not { } low || Read(second, b.Interval) is not { } high ||
            low.Evaluate(low.DomainEnd).OffsetFrom(high.Evaluate(high.DomainStart)).Length >
                FaceUvRegion.ReadResolution(face.Surface.ActiveSurfaceBounds))
            return null;
        return BSplineCurve.Join([new(low), new(high)])?.Reparameterize(joined.Interval);

        static BSplineCurve? Read(BrepTrim trim, ParameterInterval interval)
        {
            var curve = trim.ParameterCurve;
            return BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd))?.Reparameterize(interval);
        }
    }
}
