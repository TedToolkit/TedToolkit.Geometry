// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/contact.rs::{point_in,on_face,nearest_edge_point,closest_on,witness_from}.

namespace TedToolkit.Geometry;

internal sealed partial class NativePreparedBrepContact
{
    private static bool? FindMaterialContainment(Brep inner, Patch[] patches, NativePreparedBrepContact outer)
    {
        var shellSides = new (int First, int Second)[inner.Faces.Length];
        Array.Fill(shellSides, (-1, -1));
        for (var i = 0; i < inner.Shells.Length; i++)
            foreach (var use in inner.GetShell(new(i)).Faces)
            {
                ref var sides = ref shellSides[use.Face.Index];
                if (use.IsReversed)
                    sides.Second = i;
                else
                    sides.First = i;
            }

        var byShell = new SortedDictionary<(int First, int Second), List<Patch>>();
        foreach (var patch in patches)
        {
            var (first, second) = shellSides[patch.Face.Id.Index];
            if (first < 0 && second < 0)
                return null;
            var key = first <= second ? (first, second) : (second, first);
            if (!byShell.TryGetValue(key, out var group))
                byShell.Add(key, group = []);
            group.Add(patch);
        }
        if (byShell.Count == 0)
            return null;

        var tolerance = outer._body.Tolerance;
        var clear = 2 * tolerance;
        foreach (var group in byShell.Values)
        {
            var outside = false;
            foreach (var patch in group)
            {
                if (ReadFacePoint(patch.Face, patch.Hull.Midpoint) is not { } point)
                    continue;
                // The pinned clearance check reads the other face's whole UV rectangle.
                // Its trim-enclosed distance can be positive when this check is still inconclusive.
                if (outer._faces.Any(face => face.ReadSupportDistanceLowerBound(point.Point, clear) <= clear))
                    continue;
                try
                {
                    var classification = outer._body.ClassifyPoint(point.Point, includeBoundary: true, tolerance, tolerance);
                    if (classification.Region is not { } region)
                        return null;
                    if (!outer._body.GetRegion(region).IsVoid)
                        return true;
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    return null;
                }
                outside = true;
                break;
            }
            if (!outside)
                return null;
        }
        return false;
    }

    private static BrepBoundaryPoint? ReadFacePoint(Face face, Point2d uv)
    {
        var location = face.ReadLocation(uv);
        if (location is not (BrepFacePointLocation.Interior or BrepFacePointLocation.Edge or BrepFacePointLocation.Vertex))
            return null;

        var point = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
        if (location == BrepFacePointLocation.Interior)
            return new(face.Id, uv, point);

        BrepBoundaryPoint? best = null;
        var distance = double.PositiveInfinity;
        foreach (var loop in face.Body.GetFace(face.Id).Loops)
        {
            var boundary = face.Body.GetLoop(loop);
            for (var i = 0; i < boundary.TrimCount; i++)
            {
                var trim = boundary.GetTrim(i);
                if (trim.Edge is not { } id || trim.ParameterCurve is not { } parameterCurve)
                    continue;
                try
                {
                    if (face.Body.ClosestPointOnEdge(id, point, face.Body.Tolerance) is not { EdgeParameter: { } t } hit ||
                        !(hit.Distance < distance))
                        continue;
                    var active = face.Body.GetEdge(id).Interval;
                    if (!(active.Length > 0))
                        continue;
                    var fraction = (t - active.Min) / active.Length;
                    var coordinates = parameterCurve.Evaluate(double.Lerp(parameterCurve.DomainStart, parameterCurve.DomainEnd, fraction));
                    best = new(face.Id, new(coordinates.X, coordinates.Y), hit.Point);
                    distance = hit.Distance;
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    // An edge whose closest point cannot be solved supplies no candidate.
                }
            }
        }
        return best;
    }

    private sealed partial class BracketSearch
    {
        private void ImproveWitness(Pair pair)
        {
            var first = ReadFacePoint(pair.First.Face, pair.First.Hull.Midpoint);
            var second = ReadFacePoint(pair.Second.Face, pair.Second.Hull.Midpoint);
            for (var i = 0; i < WitnessProjections; i++)
            {
                if (first is { } p && ClosestOn(pair.Second.Face, p.Point) is { } q)
                    second = q;
                if (second is { } b && ClosestOn(pair.First.Face, b.Point) is { } a)
                    first = a;
                if (first is { } at && second is { } bt)
                    Offer(pair, at, bt);
            }
        }

        private static BrepBoundaryPoint? ClosestOn(Face face, Point3d target)
        {
            try
            {
                var natural = face.NaturalSurface.ActiveSurfaceBounds;
                if (face.Plane is { } plane)
                    return ReadFacePoint(face, natural.Clamp(SurfaceIntersections.ProjectToPlane(plane, target)));
                return face.NaturalSurface.TryDropPoint(target, out var drop, natural)
                    ? ReadFacePoint(face, drop.Parameters) : null;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }

        private void Offer(Pair pair, BrepBoundaryPoint first, BrepBoundaryPoint second)
        {
            var p = first.Point;
            var q = second.Point;
            var size = Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z) + Math.Abs(q.X) + Math.Abs(q.Y) + Math.Abs(q.Z);
            var gamma = CertifiedGeometry.Gamma(5);
            var upper = Math.Sqrt(p.OffsetFrom(q).LengthSquared) * (1 + gamma) + gamma * size;
            upper += pair.First.Face.DefinitionDeviation ?? 0;
            upper += pair.Second.Face.DefinitionDeviation ?? 0;
            if (upper < _upper)
            {
                _upper = upper;
                _witness = new(first, second);
            }
        }
    }
}
