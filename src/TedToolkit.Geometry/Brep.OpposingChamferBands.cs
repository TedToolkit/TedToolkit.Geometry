// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts prepare, OpposingBisector::from_prepared and retained_contact in
// blend/fillet_executive/session/planar_bands/opposing.rs for fixed, planar end caps.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct BandCap(Point3d Origin, Vector3d Inward, Vector3d TowardFar, double Length,
        bool IsConvex, double EdgeTolerance, Vector3d WallNormal);

    private readonly record struct LandRail(Point3d First, Point3d Last, Vector3d Inward, Vector3d Down, BandCap Start, BandCap End);

    private readonly record struct LandContact(BrepFaceId Face, Point3d At, double Fit, bool Overlaps, bool HasSeparation,
        LandRail First, LandRail Second);

    internal bool TryReadOpposingChamferOverlap(BrepEdgeId first, BrepEdgeId second, double width,
        CancellationToken token, out (BrepFaceId Face, Point3d At, double Fit) contact)
    {
        contact = default;
        if (!TryReadOpposingChamferContact(first, second, width, token, out var found) || !found.Overlaps)
            return false;
        contact = (found.Face, found.At, found.Fit);
        return true;
    }

    private bool TryReadOpposingChamferContact(BrepEdgeId first, BrepEdgeId second, double width,
        CancellationToken token, out LandContact contact)
    {
        contact = default;
        if (first == second || !(width > 0 && double.IsFinite(width))) return false;
        var firstUses = GetRadialEdgeUses(first);
        var secondUses = GetRadialEdgeUses(second);
        if (firstUses.Length != 2 || secondUses.Length != 2) return false;
        foreach (var aUse in firstUses)
        foreach (var bUse in secondUses)
        {
            if (aUse.Face != bUse.Face || aUse.LoopIndex == bUse.LoopIndex ||
                aUse.LoopIndex == 0 || bUse.LoopIndex == 0) continue;
            var face = GetFace(aUse.Face);
            if (ReadJoinPlane(face) is not { } plane ||
                !TryReadLandRail(first, aUse, plane.Normal, out var a) ||
                !TryReadLandRail(second, bUse, plane.Normal, out var b) || a.Inward.Dot(b.Inward) >= 0)
                return false;
            // Exactly parallel lines use the parallel minimizing family.
            if (!FloatingPointExpansion.TryCross(a.Last.OffsetFrom(a.First), b.Last.OffsetFrom(b.First), out var cross) ||
                FloatingPointExpansion.IsZero(cross.X) && FloatingPointExpansion.IsZero(cross.Y) && FloatingPointExpansion.IsZero(cross.Z))
                return false;
            var m = a.Inward.Subtract(b.Inward).Scale(width);
            var squared = m.Dot(m);
            var length = Math.Sqrt(squared);
            if (!(length > 0 && double.IsFinite(length))) return false;
            var along = plane.Normal.Cross(m).Divide(length);
            var slope = plane.Normal.Dot(a.Inward.Cross(b.Inward)) / length;
            if (slope < 0) (along, slope) = (along.Scale(-1), -slope);
            var seed = a.First.Midpoint(a.Last).Midpoint(b.First.Midpoint(b.Last));
            var origin = seed.Along(plane.Normal, -seed.OffsetFrom(a.First).Dot(plane.Normal));
            for (var i = 0; i < 2; i++)
            {
                var residual = width * origin.OffsetFrom(a.First).Dot(a.Inward) - width * origin.OffsetFrom(b.First).Dot(b.Inward);
                origin = origin.Along(m, -residual / squared);
            }
            var scale = .5 * (origin.OffsetFrom(a.First).Dot(a.Inward) / width + origin.OffsetFrom(b.First).Dot(b.Inward) / width);
            var low = double.NegativeInfinity;
            var high = double.PositiveInfinity;
            bool lowClosed = false, highClosed = false;
            if (!Clip(scale, slope, false)) return false;
            foreach (var cap in new[] { a.Start, a.End, b.Start, b.End })
            {
                var intercept = origin.OffsetFrom(cap.Origin).Dot(cap.Inward);
                var derivative = along.Dot(cap.Inward);
                var closed = true;
                if (cap.IsConvex && derivative != 0)
                {
                    var crossing = origin.Along(along, -intercept / derivative);
                    closed = crossing.OffsetFrom(cap.Origin).Dot(cap.TowardFar) <= cap.Length + cap.EdgeTolerance;
                }
                if (!Clip(intercept, derivative, closed)) return false;
            }
            if (!double.IsFinite(low) || !double.IsFinite(high) || !(slope > 0)) return false;
            var atMinimum = origin.Along(along, low);
            // If another boundary removes the minimum we need the full trimmed-bisector intersection.
            // Accept only minima strictly inside this land and a retained interior witness when the cap is open.
            if (!IsInterior(atMinimum)) return false;
            var witness = lowClosed ? atMinimum : origin.Along(along, double.Lerp(low, high, .5));
            if (!lowClosed && !IsInterior(witness)) return false;
            var da = atMinimum.OffsetFrom(a.First).Dot(a.Inward);
            var db = atMinimum.OffsetFrom(b.First).Dot(b.Inward);
            var fit = Math.Max(da, db);
            var coordinate = Math.Max(atMinimum.MaximumMagnitude, Math.Max(Math.Max(a.First.MaximumMagnitude, a.Last.MaximumMagnitude),
                Math.Max(b.First.MaximumMagnitude, b.Last.MaximumMagnitude)));
            var rounding = CertifiedGeometry.Gamma(32) * (coordinate + 2 * width);
            if (!(da > 0 && db > 0 && double.IsFinite(fit) && rounding < 2 * width) ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid) return false;
            var overlaps = fit < width && 2 * width - (da + db) > rounding;
            var separated = fit - width > Tolerance + rounding;
            contact = new(aUse.Face, witness, fit, overlaps, separated, a, b);
            return true;

            bool IsInterior(Point3d point) => point.IsFinite &&
                ClassifyFaceUv(aUse.Face, plane.GetParameters(point)).Location == BrepFacePointLocation.Interior;

            bool Clip(double constant, double linear, bool closed)
            {
                if (!double.IsFinite(constant) || !double.IsFinite(linear)) return false;
                if (linear == 0) return closed ? constant >= 0 : constant > 0;
                var bound = -constant / linear;
                if (!double.IsFinite(bound)) return false;
                if (linear > 0)
                {
                    if (bound > low) (low, lowClosed) = (bound, closed);
                    else if (bound == low) lowClosed &= closed;
                }
                else
                {
                    if (bound < high) (high, highClosed) = (bound, closed);
                    else if (bound == high) highClosed &= closed;
                }
                return low < high || low == high && lowClosed && highClosed;
            }
        }
        return false;
    }

    private bool TryReadLandRail(BrepEdgeId id, BrepEdgeUseReference use, Vector3d normal, out LandRail rail)
    {
        rail = default;
        var edge = GetEdge(id);
        if (!IsAffineBooleanEdge(edge.Curve) || edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
            start == end || !TryGetEdgeUseBinormal(use, edge.Interval.Midpoint, new(use.Face, false), out var frame,
                projectWhenTrimMissing: true)) return false;
        var uses = GetRadialEdgeUses(id);
        var wallUse = uses[0].Face == use.Face ? uses[1] : uses[0];
        var wall = wallUse.Face;
        var p = edge.Curve.Evaluate(edge.Interval.Min);
        var q = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        if (ReadJoinPlane(GetFace(wall)) is not { } wallPlane || Math.Abs(wallPlane.Normal.Dot(normal)) > 1e-12 ||
            !q.OffsetFrom(p).TryNormalizeDirection(out var tangent) || Math.Abs(normal.Dot(tangent)) > 1e-12 ||
            !TryProjectChamferBandNormal(wallPlane.Normal, normal, wallPlane.Normal.Dot(frame.Binormal) < 0 ? -1 : 1,
                out var projected) || Math.Abs(projected.Dot(tangent)) > 1e-12 ||
            !normal.Cross(tangent).TryNormalizeDirection(out var inward)) return false;
        if (inward.Dot(projected) < 0) inward = inward.Scale(-1);
        if (!TryGetEdgeUseBinormal(wallUse, edge.Interval.Midpoint, new(wall, false), out var wallFrame,
                projectWhenTrimMissing: true) || !ReadCap(start, p, tangent, out var from) || !ReadCap(end, q, tangent.Scale(-1), out var to))
            return false;
        rail = new(p, q, inward, wallFrame.Binormal, from, to);
        return true;

        bool ReadCap(BrepVertexId vertex, Point3d origin, Vector3d fromEnd, out BandCap cap)
        {
            cap = default;
            BrepEdgeId? connector = null;
            foreach (var loopId in GetFace(use.Face).Loops)
            foreach (var other in GetLoop(loopId).Edges)
            {
                if (other.Edge == id) continue;
                var boundary = GetEdge(other.Edge);
                if (boundary.StartVertex != vertex && boundary.EndVertex != vertex) continue;
                if (connector.HasValue) return false;
                connector = other.Edge;
            }
            if (connector is not { } capEdge) return false;
            var candidate = GetEdge(capEdge);
            var sides = GetRadialEdgeUses(capEdge);
            if (sides.Length != 2 || !IsAffineBooleanEdge(candidate.Curve)) return false;
            var capFace = sides[0].Face == use.Face ? sides[1].Face : sides[0].Face;
            if (capFace == wall || ReadJoinPlane(GetFace(capFace)) is not { } capPlane) return false;
            var adjacent = false;
            foreach (var loopId in GetFace(wall).Loops)
            foreach (var other in GetLoop(loopId).Edges)
            {
                var boundary = GetEdge(other.Edge);
                if (boundary.StartVertex != vertex && boundary.EndVertex != vertex) continue;
                foreach (var side in GetRadialEdgeUses(other.Edge))
                    adjacent |= side.Face == capFace;
            }
            if (!adjacent) return false;
            var near = candidate.Curve.Evaluate(candidate.Interval.Min);
            var far = candidate.Curve.Evaluate(candidate.Interval.Max, SplineKnotSide.Left);
            if (near.OffsetFrom(origin).Length > far.OffsetFrom(origin).Length) (near, far) = (far, near);
            var span = far.OffsetFrom(near);
            if (!span.TryGetLengthAndDirection(out var length, out var direction) ||
                !normal.Cross(direction).TryNormalizeDirection(out var capInward)) return false;
            var align = fromEnd.Dot(capInward);
            if (Math.Abs(align) <= 1e-12) return false;
            if (align < 0) capInward = capInward.Scale(-1);
            cap = new(origin, capInward, direction, length, direction.Dot(inward) > 0, edge.Tolerance, capPlane.Normal);
            return true;
        }
    }
}
