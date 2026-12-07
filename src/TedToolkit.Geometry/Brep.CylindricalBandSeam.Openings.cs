// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the seam completion in topology/brep/seam_turn.rs for interior cylindrical openings.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct BandSeamOpening(double Seam, BrepVertexId LowVertex, BrepVertexId HighVertex,
        double LowStation, double HighStation);

    private sealed record BandSeamInterruption(BrepVertexId LowVertex, BrepVertexId HighVertex,
        double LowStation, double HighStation, BrepTrim[] AtMaximum, BrepTrim[] AtMinimum);

    private Brep? PrepareBandSeamOpenings(BrepFaceId wall, BSplineSurface chart, bool swapped, double parameter,
        CancellationToken cancellationToken, out Dictionary<BrepLoopId, BandSeamOpening> openings)
    {
        openings = [];
        var face = GetFace(wall);
        if (face.Loops.Length == 1)
            return this;
        var bounds = chart.ActiveSurfaceBounds;
        var period = bounds.Width;
        var resolution = 1e-11 * period;
        var vertices = _vertices.ToList();
        var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
        foreach (var id in face.Loops[1..])
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!ReadBandHoleTrims(GetLoop(id), swapped, out var trims, out var angular) || angular.Length >= period - resolution)
                return null;
            var previous = parameter + Math.Floor((angular.Min - parameter) / period) * period;
            var seam = angular.Min <= previous + resolution ? previous : previous + period;
            if (angular.Max < seam - resolution)
                continue;
            var origin = swapped ? new Point3d(0, seam, 0) : new(seam, 0, 0);
            var plane = new Plane3d(origin, swapped ? new(0, 1, 0) : new(1, 0, 0));
            var contacts = new Dictionary<BrepVertexId, double>();
            foreach (var trim in trims)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var spline = (BSplineCurve)trim.ParameterCurve;
                var edgeId = trim.Edge!.Value;
                var edge = GetEdge(edgeId);
                var range = new ParameterInterval(spline.DomainStart, spline.DomainEnd);
                foreach (var hit in spline.IntersectPlane(plane, coplanarTolerance: resolution))
                {
                    var at = hit.Parameters.Min;
                    var fraction = (at - range.Min) / range.Length;
                    var station = swapped ? hit.Point.X : hit.Point.Y;
                    if (hit.IsRange)
                    {
                        // A full trim that coincides with the ruling already bounds both faces.
                        // Its neighboring paths can reuse the two existing endpoints.
                        var last = (hit.Parameters.Max - range.Min) / range.Length;
                        if (fraction > 1e-11 || last < 1 - 1e-11 ||
                            !AddEndpoint(contacts, edge.StartVertex, spline.Evaluate(range.Min), edge.Tolerance) ||
                            !AddEndpoint(contacts, edge.EndVertex, spline.Evaluate(range.Max, SplineKnotSide.Left), edge.Tolerance))
                            return null;
                        continue;
                    }
                    if (fraction <= 1e-11 || fraction >= 1 - 1e-11)
                    {
                        var start = fraction <= 1e-11;
                        var endpointUv = start ? spline.Evaluate(range.Min) : spline.Evaluate(range.Max, SplineKnotSide.Left);
                        if (!AddEndpoint(contacts, start ? edge.StartVertex : edge.EndVertex, endpointUv, edge.Tolerance))
                            return null;
                        continue;
                    }
                    var tangent = spline.EvaluateJet(at, hit.Side).FirstDerivative;
                    var across = swapped ? tangent.Y : tangent.X;
                    if (Math.Abs(across) * range.Length <= resolution ||
                        !(bounds.V.Min < station && station < bounds.V.Max))
                        return null;
                    var t = edge.Interval.Evaluate(fraction);
                    var point = edge.Curve.Evaluate(t);
                    if (point.OffsetFrom(chart.Evaluate(parameter, station)).Length > Math.Max(Tolerance, edge.Tolerance))
                        return null;
                    var vertex = new BrepVertexId(vertices.Count);
                    vertices.Add(new(point) { Tolerance = Math.Max(Tolerance, edge.Tolerance) });
                    contacts.Add(vertex, station);
                    if (!cuts.TryGetValue(edgeId, out var sites))
                        cuts.Add(edgeId, sites = []);
                    sites.Add((t, vertex));
                }
            }
            if (contacts.Count != 2)
                return null;
            var ordered = contacts.OrderBy(contact => contact.Value).ToArray();
            var (low, high) = (ordered[0], ordered[1]);
            if (high.Value - low.Value <= 1e-11 * bounds.Height)
                return null;
            openings.Add(id, new(seam, low.Key, high.Key, low.Value, high.Value));
        }
        if (cuts.Count == 0)
            return this;
        foreach (var sites in cuts.Values)
            sites.Sort((a, b) => a.Parameter.CompareTo(b.Parameter));
        return ApplyBoundarySplits([.. vertices], cuts, cancellationToken, preserveMatchedTrimParameters: true).Body;

        bool AddEndpoint(Dictionary<BrepVertexId, double> contacts, BrepVertexId? vertex, Point3d uv, double edgeTolerance)
        {
            var station = swapped ? uv.X : uv.Y;
            if (vertex is not { } id || !(bounds.V.Min < station && station < bounds.V.Max) ||
                GetVertex(id).Point.OffsetFrom(chart.Evaluate(parameter, station)).Length > Math.Max(Tolerance, edgeTolerance))
                return false;
            return contacts.TryAdd(id, station) || Math.Abs(contacts[id] - station) <= 1e-11 * bounds.Height;
        }
    }

    private bool TryCarryBandSeamOpenings(BrepFace face, BrepLoop[] loops, Bounds2d domain, bool swapped,
        IReadOnlyDictionary<BrepLoopId, BandSeamOpening> cuts, CancellationToken cancellationToken,
        out BandSeamInterruption[] interruptions)
    {
        var resolution = 1e-11 * domain.Width;
        var crossed = new List<BandSeamInterruption>();
        interruptions = [];
        foreach (var id in face.Loops[1..])
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!ReadBandHoleTrims(GetLoop(id), swapped, out var trims, out var angular))
                return false;
            if (!cuts.TryGetValue(id, out var cut))
            {
                var step = -Math.Floor((angular.Min - domain.U.Min) / domain.Width) * domain.Width;
                if (angular.Min + step <= domain.U.Min + resolution || angular.Max + step >= domain.U.Max - resolution)
                    return false;
                if (step != 0)
                    loops[id.Index] = new(trims.Select(trim => ShiftHoleTrim(trim, swapped, step)).ToArray());
                continue;
            }
            // Build the paths in the angular-first chart. Reversing the complete boundary
            // later restores the natural winding for a transposed cylinder.
            if (swapped)
            {
                Array.Reverse(trims);
                for (var i = 0; i < trims.Length; i++)
                    trims[i] = trims[i] with { IsReversed = !trims[i].IsReversed };
            }
            if (ReadPath(trims, cut.LowVertex, cut.HighVertex, domain.U.Max - cut.Seam) is not { } max ||
                ReadPath(trims, cut.HighVertex, cut.LowVertex, domain.U.Min - cut.Seam) is not { } min ||
                max.Length + min.Length != trims.Length)
                return false;
            crossed.Add(new(cut.LowVertex, cut.HighVertex, cut.LowStation, cut.HighStation, max, min));
        }
        crossed.Sort((a, b) => a.LowStation.CompareTo(b.LowStation));
        var station = domain.V.Min;
        var slack = 1e-11 * domain.Height;
        foreach (var crossing in crossed)
        {
            if (crossing.LowStation - station <= slack)
                return false;
            station = crossing.HighStation;
        }
        if (domain.V.Max - station <= slack)
            return false;
        interruptions = [.. crossed];
        return true;

        BrepTrim[]? ReadPath(BrepTrim[] trims, BrepVertexId start, BrepVertexId stop, double shift)
        {
            var first = Array.FindIndex(trims, trim => StartOfBandTrim(trim) == start);
            if (first < 0)
                return null;
            var path = new List<BrepTrim>();
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = ShiftHoleTrim(trims[(first + i) % trims.Length], swapped, shift);
                foreach (var point in ((BSplineCurve)trim.ParameterCurve).ControlPoints)
                    if (!domain.U.Contains(swapped ? point.Y : point.X, resolution))
                        return null;
                path.Add(trim);
                if (EndOfBandTrim(trim) == stop)
                    return [.. path];
            }
            return null;
        }
    }

    private static bool ReadBandHoleTrims(BrepLoop loop, bool swapped, out BrepTrim[] trims, out ParameterInterval angular)
    {
        angular = default;
        trims = new BrepTrim[loop.TrimCount];
        if (loop.TrimCount == 0)
            return false;
        var first = double.PositiveInfinity;
        var last = double.NegativeInfinity;
        for (var i = 0; i < trims.Length; i++)
        {
            var trim = loop.GetTrim(i);
            var curve = trim.ParameterCurve;
            if (trim.Edge is null ||
                BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd)) is not { } spline)
                return false;
            trims[i] = trim with { ParameterCurve = spline };
            foreach (var point in spline.ControlPoints)
            {
                var u = swapped ? point.Y : point.X;
                first = Math.Min(first, u);
                last = Math.Max(last, u);
            }
        }
        angular = new(first, last);
        return true;
    }

    private static BrepTrim ShiftHoleTrim(BrepTrim trim, bool swapped, double shift) => shift == 0 ? trim :
        trim with
        {
            ParameterCurve = TranslateUvSpline((BSplineCurve)trim.ParameterCurve, swapped ? new(0, shift) : new(shift, 0)),
        };

    private BrepVertexId? StartOfBandTrim(BrepTrim trim)
    {
        var edge = GetEdge(trim.Edge!.Value);
        return trim.IsReversed ? edge.EndVertex : edge.StartVertex;
    }

    private BrepVertexId? EndOfBandTrim(BrepTrim trim)
    {
        var edge = GetEdge(trim.Edge!.Value);
        return trim.IsReversed ? edge.StartVertex : edge.EndVertex;
    }
}
