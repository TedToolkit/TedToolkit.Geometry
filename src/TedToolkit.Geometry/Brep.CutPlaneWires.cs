// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts wire splitting and classification in SolidCore's topology/brep/cutting.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep FilterCutPlaneWires(Plane3d plane, double zone, IReadOnlySet<BrepFaceId> discardedFaces,
        CancellationToken cancellationToken)
    {
        if (!HasUnattachedTopology(this))
            return this;
        var stations = new Dictionary<BrepEdgeId, SortedSet<double>>();
        foreach (var id in ReadPiecewiseWireIds())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b)
                throw new InvalidOperationException("A cutting wire needs both endpoint vertices.");
            var first = GetVertex(a);
            var last = GetVertex(b);
            var (spline, conic) = ReadPiecewiseWireSpline(edge);
            foreach (var contact in spline.IntersectPlane(plane, coplanarTolerance: zone))
            {
                AddStation(contact.Parameters.Min);
                if (contact.IsRange)
                    AddStation(contact.Parameters.Max);
            }

            void AddStation(double parameter)
            {
                var t = MapPiecewiseWireParameter(edge, spline, conic, parameter);
                if (!(edge.Interval.Min < t && t < edge.Interval.Max))
                    return;
                var position = edge.Curve.Evaluate(t, SplineKnotSide.Right);
                if (position.OffsetFrom(first.Point).Length <= zone + first.Tolerance ||
                    position.OffsetFrom(last.Point).Length <= zone + last.Tolerance)
                    return;
                if (!stations.TryGetValue(id, out var candidates))
                    stations.Add(id, candidates = []);
                candidates.Add(t);
            }
        }

        var split = ApplyPiecewiseWireStations(stations, zone, cancellationToken);
        var shells = new List<BrepShell>();
        var attached = new HashSet<BrepVertexId>();
        var points = new Dictionary<BrepVertexId, BrepRegionId>();
        var edited = !ReferenceEquals(split, this);
        foreach (var shell in split._shells)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!shell.Faces.IsEmpty)
                shells.Add(new(shell.Region, shell.Faces.ToArray()));
            foreach (var id in shell.WireEdges)
            {
                var edge = split.GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    throw new InvalidOperationException("A cutting wire needs both endpoint vertices.");
                var a = Height(split.GetVertex(start).Point);
                var b = Height(split.GetVertex(end).Point);
                var middle = Height(edge.Curve.Evaluate(edge.Interval.Evaluate(.45678), SplineKnotSide.Right));
                if (Math.Abs(middle) <= zone)
                    middle = Height(edge.Curve.Evaluate(edge.Interval.Evaluate(.65432), SplineKnotSide.Right));
                var high = Math.Max(Math.Max(a, b), middle);
                if (Math.Min(Math.Min(a, b), middle) < -zone && high > zone)
                    throw new InvalidOperationException("A wire still crosses the cutting plane after subdivision.");
                if (high <= zone)
                {
                    shells.Add(new(shell.Region, [], [id]));
                    attached.Add(start);
                    attached.Add(end);
                    continue;
                }
                edited = true;
                if (a <= zone)
                    points.TryAdd(start, shell.Region);
                if (b <= zone)
                    points.TryAdd(end, shell.Region);
            }
            if (shell.Vertex is { } point)
            {
                if (Height(split.GetVertex(point).Point) <= zone)
                    points.TryAdd(point, shell.Region);
                else
                    edited = true;
            }
        }
        if (!edited)
            return this;
        // A clipped wire can leave a point at an endpoint shared with a surviving face.
        // That vertex still belongs to the face and must not gain a point shell.
        if (points.Count != 0)
            for (var i = 0; i < split._faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!discardedFaces.Contains(new(i)))
                    attached.UnionWith(split.GetFaceBoundary(split._faces[i]).Vertices);
            }
        foreach (var (vertex, owner) in points)
            if (!attached.Contains(vertex))
                shells.Add(new(owner, [], [], vertex));

        var byRegion = shells.Select((shell, index) => (shell.Region, Id: new BrepShellId(index))).ToLookup(entry => entry.Region, entry => entry.Id);
        var regions = split._regions.Select((region, index) => new BrepRegion(region.IsExterior, [.. byRegion[new(index)]], region.IsVoid)).ToArray();
        return new Brep(split._vertices, split._edges, split._loops, split._faces, [.. shells], regions,
            split._authoredRadialUses, tolerance: Tolerance);

        double Height(Point3d point)
        {
            var distance = point.OffsetFrom(plane.Origin).Dot(plane.Normal);
            return double.IsFinite(distance) ? distance : throw new ArithmeticException("A wire's plane distance exceeds double precision.");
        }
    }
}
