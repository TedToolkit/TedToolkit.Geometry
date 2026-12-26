// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts operation-scoped trim preparation and kept face caches in query/brep/ray.rs and ray/live.rs.

using System.Collections.Concurrent;

namespace TedToolkit.Geometry;

/// <summary>Represents reusable ray queries against one immutable B-rep snapshot.</summary>
/// <remarks>Concurrent rays share body and surface bounds, point-topology search and trim preparation. A face's trim data is built at most once for this
/// object, when a contact first needs it. Recovered curves belong to the query and leave the snapshot unchanged.</remarks>
public sealed class PreparedBrepRayQueries
{
    private readonly Brep _body;
    private readonly ConcurrentDictionary<BrepFaceId, Lazy<FaceUvRegion>> _regions = new();
    private readonly ConcurrentDictionary<BrepFaceId, Lazy<CylinderFaceLabel?>> _rayCylinders = new();
    private readonly ConcurrentDictionary<BrepFaceId, Lazy<PreparedBrepFaceQueries?>> _rayClassifiers = new();
    private readonly Lazy<Bounds3d> _bodyBounds;
    private readonly Lazy<Bounds3d[]> _faceRayBounds;
    private readonly Lazy<TopologyBoundsIndex?> _pointIndex;

    internal PreparedBrepRayQueries(Brep body)
    {
        _body = body;
        _bodyBounds = new(() => body.GetBounds(modelTolerance: body.Tolerance));
        _faceRayBounds = new(() => ReadFaceBounds(body));
        _pointIndex = new(() => CreatePointIndex(body));
    }

    internal Bounds3d ReadBodyBounds() => _bodyBounds.Value;
    internal Bounds3d ReadFaceRayBounds(BrepFaceId face) => _faceRayBounds.Value[face.Index];
    internal TopologyBoundsIndex? ReadPointIndex() => _pointIndex.Value;

    internal int[]? FindVertexCandidates(Point3d point, double tolerance) =>
        TryPointBox(point, tolerance, out var box) ? ReadPointIndex()?.FindVertices(box) : null;

    internal int[]? FindEdgeCandidates(Point3d point, double tolerance) =>
        TryPointBox(point, tolerance, out var box) ? ReadPointIndex()?.FindEdges(box) : null;

    internal int[]? FindFaceCandidates(Point3d point, double tolerance) =>
        TryPointBox(point, tolerance, out var box) ? ReadPointIndex()?.FindFaces(box) : null;

    private static Bounds3d[] ReadFaceBounds(Brep body)
    {
        var result = new Bounds3d[body.Faces.Length];
        for (var i = 0; i < result.Length; i++)
        {
            var id = new BrepFaceId(i);
            var face = body.GetFace(id);
            result[i] = face.Plane is null ? face.Surface.GetControlNetBounds() :
                body.GetFaceBounds(id, modelTolerance: face.Tolerance);
        }
        return result;
    }

    private static TopologyBoundsIndex? CreatePointIndex(Brep body)
    {
        // Geometry unsupported by the exact enclosure paths keeps the original full search.
        // The index is an acceleration of topology candidate discovery, never a requirement for it.
        try
        {
            return new(body.Vertices.Length, body.Edges.Length, body.Faces.Length,
                i => Pad(new Bounds3d(body.GetVertex(new(i)).Point)),
                i => Pad(ReadEdgeSupport(body.GetEdge(new(i)))),
                i => Pad(body.GetFace(new(i)).Surface.GetControlNetBounds()),
                body.Tolerance, polygon: false, CancellationToken.None);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException or InvalidOperationException)
        {
            return null;
        }

        static Bounds3d Pad(Bounds3d box) => box.Expand(Line3d.EffectiveZero * (1 + box.MaximumMagnitude));
    }

    private static Bounds3d ReadEdgeSupport(BrepEdge edge)
    {
        var interval = edge.Interval;
        var curve = edge.Curve;
        if (!(curve.DomainStart <= interval.Min && interval.Max <= curve.DomainEnd))
            throw new NotSupportedException("The edge has an extrapolated curve interval.");
        // Full positive control hulls avoid the approximate line-endpoint shortcut of the
        // regular edge box. An overly large enclosure still preserves the native point search.
        switch (curve)
        {
            case BSplineCurve spline:
                return ReadHull(spline.ControlPoints);
            case Polyline3d line:
                return ReadHull(line.Points);
            case LineSegment3d segment:
                return new Bounds3d(segment.Start, segment.End);
            case Line3d line:
                return new Bounds3d(line.Evaluate(interval.Min), line.Evaluate(interval.Max)).Include(line.Origin);
            case Circle3d circle:
                return ReadConicBounds(circle.Frame, circle.Radius, circle.Radius);
            case CircularArc3d arc:
                return ReadConicBounds(arc.Circle.Frame, arc.Circle.Radius, arc.Circle.Radius);
            case Ellipse3d ellipse:
                return ReadConicBounds(ellipse.Frame, ellipse.XRadius, ellipse.YRadius);
            case EllipticalArc3d arc:
                return ReadConicBounds(arc.Ellipse.Frame, arc.Ellipse.XRadius, arc.Ellipse.YRadius);
            default:
                throw new NotSupportedException("The edge has no exact support enclosure for the kept ray queries.");
        }

        static Bounds3d ReadHull(ReadOnlySpan<Point3d> points)
        {
            var bounds = Bounds3d.Empty;
            foreach (var point in points)
                bounds = bounds.Include(point);
            return bounds;
        }

        static Bounds3d ReadConicBounds(Frame3d frame, double radiusX, double radiusY) =>
            new Bounds3d(frame.Origin).Expand(radiusX * frame.XAxis.Length + radiusY * frame.YAxis.Length);
    }

    private static bool TryPointBox(Point3d point, double tolerance, out Bounds3d box)
    {
        var low = new Point3d(Math.BitDecrement(point.X - tolerance),
            Math.BitDecrement(point.Y - tolerance), Math.BitDecrement(point.Z - tolerance));
        var high = new Point3d(Math.BitIncrement(point.X + tolerance),
            Math.BitIncrement(point.Y + tolerance), Math.BitIncrement(point.Z + tolerance));
        box = new(low, high);
        return low.IsFinite && high.IsFinite;
    }

    /// <inheritdoc cref="Brep.FindFirstFaceHit(Point3d, Vector3d)"/>
    public BrepFaceRayHit? FindFirstFaceHit(Point3d origin, Vector3d direction) =>
        _body.FindFirstFaceHit(origin, direction, this);

    /// <inheritdoc cref="Brep.FindFaceHits(Point3d, Vector3d)"/>
    public BrepFaceHit[] FindFaceHits(Point3d origin, Vector3d direction) => _body.FindFaceHits(origin, direction, this);

    internal FaceUvRegion ReadRegion(BrepFaceId face) => _regions.GetOrAdd(face,
        static (id, body) => new(() => CreateRegion(body, id)), _body).Value;

    internal CylinderFaceLabel? ReadRayCylinder(BrepFaceId face) => _rayCylinders.GetOrAdd(face,
        static (id, body) => new(() => CertifyCylinder(body.GetFace(id))), _body).Value;

    internal PreparedBrepFaceQueries? ReadRayClassifier(BrepFaceId face) => _rayClassifiers.GetOrAdd(face,
        static (id, body) => new(() => CreateClassifier(body, id)), _body).Value;

    private static PreparedBrepFaceQueries? CreateClassifier(Brep body, BrepFaceId face)
    {
        // The face classifier requires authored UV curves. The topology query can also recover missing ones.
        var entity = body.GetFace(face);
        if (entity.Loops.IsEmpty)
            return null;
        foreach (var id in entity.Loops)
        {
            var loop = body.GetLoop(id);
            for (var i = 0; i < loop.TrimCount; i++)
                if (loop.GetTrim(i).ParameterCurve is null)
                    return null;
        }
        return body.PrepareFaceQueries(face);
    }

    private static CylinderFaceLabel? CertifyCylinder(BrepFace face)
    {
        // surface/cone/p1.rs::orthonormal_axes. A label alone cannot rule out a hit on a spline.
        if (face.SurfaceLabel is not CylinderFaceLabel label || !(label.Radius > 0 && double.IsFinite(label.Radius)))
            return null;
        var x = label.Frame.XAxis;
        var y = label.Frame.YAxis;
        var z = label.Frame.ZAxis;
        if (!(Math.Abs(x.Length - 1) <= 1e-12 && Math.Abs(y.Length - 1) <= 1e-12 && Math.Abs(z.Length - 1) <= 1e-12 &&
            Math.Abs(x.Dot(y)) <= 1e-12 && Math.Abs(x.Dot(z)) <= 1e-12 && Math.Abs(y.Dot(z)) <= 1e-12))
            return null;
        return face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(label.Frame, label.Radius)) ? label : null;
    }

    internal BrepTrim ReadTrim(BrepFaceId face, int loop, int index, BrepTrim trim) =>
        trim.ParameterCurve is null ? ReadRegion(face).GetTrim(loop, index) : trim;

    private static FaceUvRegion CreateRegion(Brep body, BrepFaceId face)
    {
        var entity = body.GetFace(face);
        foreach (var id in entity.Loops)
        {
            var loop = body.GetLoop(id);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                if (loop.GetTrim(i).ParameterCurve is not null)
                    continue;
                if (body.CheckLoopClosure(new(face, false), id).Status != BrepLoopClosureStatus.Closed)
                    throw new ArithmeticException("A ray cannot prepare missing trims on an open face loop.");
                break;
            }
        }
        return new(body, entity, trimRecoveryTolerance: Math.Max(body.Tolerance, entity.Tolerance));
    }
}

public sealed partial class Brep
{
    /// <summary>Prepares a reusable ray query for this snapshot.</summary>
    /// <returns>The bound query. Faces prepare their trims on demand.</returns>
    public PreparedBrepRayQueries PrepareRayQueries() => new(this);
}
