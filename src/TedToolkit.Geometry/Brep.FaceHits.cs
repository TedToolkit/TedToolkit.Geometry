// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Ray and face_hits in solidcore/src/query/brep.rs.

namespace TedToolkit.Geometry;

/// <summary>A point where a forward ray meets a trimmed face.</summary>
/// <param name="Face">The face ID in the queried snapshot.</param>
/// <param name="Point">The point on the ray, within the body's zone tolerance of the boundary.</param>
/// <param name="Distance">The distance in model units along the unit ray direction.</param>
public readonly record struct BrepFaceHit(BrepFaceId Face, Point3d Point, double Distance);

public sealed partial class Brep
{
    private const double FaceHitShallowSolveTolerance = .001;

    /// <summary>Finds all forward ray meetings with trimmed faces, from nearest to farthest.</summary>
    /// <param name="origin">The finite start of the ray.</param>
    /// <param name="direction">The finite direction. Its length must be at least 1e-12 and it is normalized before use.</param>
    /// <returns>The face hits, with tied hits in face ID order. A miss returns an empty array.</returns>
    /// <remarks>A crossing at an edge or vertex is assigned to each incident face that the ray meets there.
    /// A face hit at the origin has distance zero. Coplanar or grazing stretches can contribute their ends
    /// where the ray enters or leaves the face. Coincident witnesses on a seam or pole are merged per face.
    /// The query recovers missing UV trims as needed and leaves the B-rep unchanged.</remarks>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArithmeticException">The ray's finite search segment or a required contact cannot be resolved.</exception>
    public BrepFaceHit[] FindFaceHits(Point3d origin, Vector3d direction) => PrepareRayQueries().FindFaceHits(origin, direction);

    internal BrepFaceHit[] FindFaceHits(Point3d origin, Vector3d direction, PreparedBrepRayQueries preparation)
    {
        if (!origin.IsFinite)
            throw new ArgumentException("A finite ray origin is required.", nameof(origin));
        if (!direction.TryGetLengthAndDirection(out var length, out var unit) || length < Line3d.EffectiveZero)
            throw new ArgumentException("A finite ray direction at least 1e-12 long is required.", nameof(direction));
        if (_faces.Length == 0)
            return [];

        var ray = new Line3d(origin, unit);
        var bounds = preparation.ReadBodyBounds();
        if (bounds.HasNegativeVolume)
            return [];
        var far = 0d;
        foreach (var corner in bounds.GetCorners())
        {
            var square = corner.OffsetFrom(origin).LengthSquared;
            if (!double.IsFinite(square))
                throw new ArithmeticException("A corner of the body bounds is at no finite distance from the ray origin.");
            far = Math.Max(far, square);
        }
        far = 2 * Math.Sqrt(far);
        if (far <= 2 * Line3d.EffectiveZero)
            return [];

        var end = ray.Evaluate(far);
        var segment = new LineSegment3d(origin, end);
        var domain = new ParameterInterval(0, 1);
        var zone = Tolerance;
        var reach = Math.Max(zone, FaceHitShallowSolveTolerance);
        var pad = 10 * reach;
        var points = new List<FaceRayPoint>();
        var stretches = new List<FaceRayStretch>();
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            var id = new BrepFaceId(i);
            var surface = face.Surface;
            var box = preparation.ReadFaceRayBounds(id);
            if (!MayMeetFaceRayBox(ray, far, box, pad))
                continue;
            var cylinder = face.SurfaceLabel is CylinderFaceLabel ? preparation.ReadRayCylinder(id) : null;
            if (TryReadAnalyticCrossings(id, face.Plane, cylinder, ray, far, reach, points))
                continue;
            var within = cylinder is null || !SegmentMissesCylinder(cylinder, origin, end, zone);
            var plain = cylinder is null || !SegmentMissesCylinder(cylinder, origin, end, FaceHitShallowSolveTolerance);
            if (!within && !plain)
                continue;
            var region = preparation.ReadRegion(id);
            if (TryReadSphericalFaceRayPoints(face, ray, far, zone, region, points))
                continue;

            if (within)
            {
                var exact = IntersectFace(surface, region, segment, zone, domain, zone, region.Domain);
                foreach (var point in exact.Points)
                    points.Add(new(point.CurvePoint));
                foreach (var overlap in exact.Overlaps)
                    stretches.Add(new(id, overlap.CurveParameters.Min * far, overlap.CurveParameters.Max * far));
            }
            if (!plain || zone == FaceHitShallowSolveTolerance)
                continue;
            var shallow = IntersectFace(surface, region, segment, FaceHitShallowSolveTolerance, domain, zone, region.Domain);
            foreach (var point in shallow.Points)
                points.Add(new(point.CurvePoint));
        }

        var hits = new List<BrepFaceHit>();
        foreach (var stretch in stretches)
        {
            TryAddEnd(stretch.Face, stretch.Start);
            TryAddEnd(stretch.Face, stretch.End);
        }
        foreach (var (point, analyticFace) in points)
        {
            var station = ray.ClosestParameterTo(point);
            if (!double.IsFinite(station))
                throw new ArithmeticException("A ray contact lies at no finite station.");
            var distance = Math.Max(0, station);
            if (analyticFace is { } source)
            {
                var location = ClassifyAnalyticRayPoint(source, point, zone, preparation);
                if (location == BrepFacePointLocation.Outside)
                    continue;
                if (location == BrepFacePointLocation.Interior)
                {
                    TryAddPoint(source);
                    continue;
                }
            }
            var boundary = FindPointBoundary(point, zone, 0, preparation, useCachedIndex: true);
            if (boundary is { Vertex: { } vertex })
            {
                var (faces, _) = ReadRayVertexIncidence(vertex);
                foreach (var face in faces)
                    TryAddPoint(face);
            }
            else if (boundary is { Edge: { } edge })
                foreach (var use in GetRadialEdgeUses(edge))
                    TryAddPoint(use.Face);
            else if (boundary is { Face: { } face })
                TryAddPoint(face);

            void TryAddPoint(BrepFaceId face)
            {
                if (!OnStretch(face, distance))
                    Add(face, point, distance);
            }
        }
        hits.Sort(static (first, second) =>
        {
            var order = first.Distance.CompareTo(second.Distance);
            return order != 0 ? order : first.Face.Index.CompareTo(second.Face.Index);
        });
        return hits.ToArray();

        bool OnStretch(BrepFaceId face, double at) =>
            stretches.Exists(s => s.Face == face && s.Start - zone <= at && at <= s.End + zone);

        void TryAddEnd(BrepFaceId face, double at)
        {
            if (!(zone < at && at < far - zone))
                return;
            var point = ray.Evaluate(at);
            var boundary = FindPointBoundary(point, zone, 0, preparation, useCachedIndex: true);
            var atSeamOrPole = boundary switch
            {
                { Edge: { } edge } => IsFaceOnBothSidesOfEdge(face, edge),
                { Vertex: { } vertex } => ReadRayVertexIncidence(vertex).IsPole,
                _ => false,
            };
            if (atSeamOrPole)
            {
                var near = 0;
                foreach (var s in stretches)
                    if (s.Face == face)
                    {
                        if (s.Start > zone && Math.Abs(s.Start - at) <= 2 * zone)
                            near++;
                        if (s.End < far - zone && Math.Abs(s.End - at) <= 2 * zone)
                            near++;
                    }
                if (near == 1)
                    Add(face, point, at);
                return;
            }

            if (boundary is { Edge: { } rim })
            {
                foreach (var use in GetRadialEdgeUses(rim))
                    if (use.Face != face && OnStretch(use.Face, at))
                    {
                        Add(face, point, at);
                        break;
                    }
            }
            else if (boundary?.Face == face)
                Add(face, point, at);
        }

        void Add(BrepFaceId face, Point3d point, double distance)
        {
            if (!hits.Exists(hit => hit.Face == face && hit.Point.OffsetFrom(point).Length <= 2 * zone))
                hits.Add(new(face, point, distance));
        }
    }

    private static bool MayMeetFaceRayBox(Line3d ray, double end, Bounds3d box, double padding)
    {
        if (!box.IsValid)
            return true;
        var lo = 0d;
        var hi = end;
        return Clip(box.X, ray.Origin.X, ray.Direction.X) && Clip(box.Y, ray.Origin.Y, ray.Direction.Y) &&
            Clip(box.Z, ray.Origin.Z, ray.Direction.Z);

        bool Clip(ParameterInterval axis, double origin, double direction)
        {
            if (direction == 0)
                return axis.Contains(origin, padding);
            var a = (Math.BitDecrement(axis.Min - padding) - origin) / direction;
            var b = (Math.BitIncrement(axis.Max + padding) - origin) / direction;
            lo = Math.Max(lo, Math.Min(a, b));
            hi = Math.Min(hi, Math.Max(a, b));
            return lo <= hi;
        }
    }

    private static bool TryReadSphericalFaceRayPoints(BrepFace face, Line3d ray, double end, double zone,
        FaceUvRegion region, List<FaceRayPoint> points)
    {
        if (face.SurfaceLabel is not SphereFaceLabel label ||
            !face.Surface.LiesOnAnalyticSupport(new SphereSurface3d(label.Frame, label.Radius)))
            return false;
        var sphere = new Sphere3d(label.Frame.Origin, label.Radius);
        Span<double> stations = stackalloc double[3];
        if (!sphere.TryIntersectLine(ray, stations, out var count))
            return false;
        var nearOrigin = false;
        foreach (var station in stations[..count])
            if (0 <= station && station <= end)
            {
                nearOrigin |= station <= 2 * zone;
                AddCandidate(station);
            }

        // When there is no crossing, a closest point within the zone is a graze.
        if (count == 0)
            AddCandidate(Math.Clamp(ray.ClosestParameterTo(sphere.Center), 0, end));
        else if (!nearOrigin)
            AddCandidate(0);
        return true;

        void AddCandidate(double station)
        {
            var point = ray.Evaluate(station);
            var gap = Math.Abs(point.OffsetFrom(sphere.Center).Length - sphere.Radius);
            var roundoff = RayEffectiveZero * (1 + point.MaximumMagnitude);
            if (gap <= zone + roundoff && ReadSphereRayWitness(face.Surface, point, roundoff) is { } witness &&
                witness.Distance <= zone + roundoff && region.Contains(witness.Parameters, zone, witness.Point))
                points.Add(new(point));
        }
    }

    private (HashSet<BrepFaceId> Faces, bool IsPole) ReadRayVertexIncidence(BrepVertexId vertex)
    {
        var faces = new HashSet<BrepFaceId>();
        var isPole = false;
        for (var i = 0; i < _faces.Length; i++)
            foreach (var loopId in _faces[i].Loops)
            {
                var loop = GetLoop(loopId);
                if (loop.Vertex == vertex)
                    faces.Add(new(i));
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    var trim = loop.GetTrim(j);
                    if (trim.SingularVertex == vertex)
                    {
                        isPole = true;
                        faces.Add(new(i));
                    }
                    else if (trim.Edge is { } edgeId)
                    {
                        var edge = GetEdge(edgeId);
                        if (edge.StartVertex == vertex || edge.EndVertex == vertex)
                            faces.Add(new(i));
                    }
                }
            }
        return (faces, isPole);
    }

    private readonly record struct FaceRayStretch(BrepFaceId Face, double Start, double End);
}
