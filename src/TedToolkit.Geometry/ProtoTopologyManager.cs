// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts proto vertex and edge storage and coincidence resolution in topology/proto_topology/p1/proto.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

internal readonly record struct ProtoVertexId(int Index);

internal readonly record struct ProtoEdgeId(int Index);

internal readonly record struct ProtoFaceId(int Index);

internal readonly record struct ProtoVertexDefinition(Point3d Position, double Tolerance,
    ProtoBoundaryContact? First = null, ProtoBoundaryContact? Second = null);

internal readonly record struct ProtoEdgeSources(ProtoBoundaryContact First, ProtoBoundaryContact Second)
{
    internal bool IsSameAs(ProtoEdgeSources other) =>
        First.HasSameEntity(other.First) && Second.HasSameEntity(other.Second);
}

internal readonly record struct ProtoEdgeDefinitionInfo(double Tolerance, ProtoEdgeSources? Sources = null,
    ICurve2d? FirstTrim = null, ICurve2d? SecondTrim = null)
{
    internal ConicSectionForm? Conic { get; init; }
    internal HeldTangentBaseRimEndpoint? HeldTangentBaseRim { get; init; }
}

internal readonly record struct ProtoEdgeCurve(ICurve3d Curve, ParameterInterval Interval, bool IsReversed = false)
{
    internal ProtoEdgeDefinitionInfo? Definition { get; init; }
}

internal readonly record struct ProtoEdge(ICurve3d Curve, ParameterInterval Interval, ProtoVertexId? Start, ProtoVertexId? End)
{
    internal double Tolerance { get; init; } = Brep.DefaultTolerance;
    internal ProtoEdgeDefinitionInfo? Definition { get; init; }
    internal ReadOnlyMemory<ProtoEdgeCurve> OtherCurves { get; init; }

    // A definition can keep its authored extent when the edge itself splits.
    internal (ICurve3d Curve, ParameterInterval Interval, bool IsReversed)? PrimaryGeometry { get; init; }
    internal bool IsSplitPart { get; init; }
    internal ProtoEdgeCurve Guide => new(Curve, Interval);
    internal ProtoEdgeCurve PrimaryCurve => (PrimaryGeometry is { } primary
        ? new ProtoEdgeCurve(primary.Curve, primary.Interval, primary.IsReversed) : Guide) with { Definition = Definition };

    internal ProtoEdge WithDefinitions(IReadOnlyList<ProtoEdgeCurve> definitions)
    {
        var primary = definitions[0];
        var secondary = new ProtoEdgeCurve[definitions.Count - 1];
        for (var i = 1; i < definitions.Count; i++)
            secondary[i - 1] = definitions[i];
        return this with
        {
            Definition = primary.Definition,
            PrimaryGeometry = ReferenceEquals(Curve, primary.Curve) && Interval == primary.Interval && !primary.IsReversed
                ? null : (primary.Curve, primary.Interval, primary.IsReversed),
            OtherCurves = secondary,
        };
    }

    // The definitions identify distinct geometric ends that still share a proto vertex.
    internal int? StartDefinition { get; init; }
    internal int? EndDefinition { get; init; }

    internal ProtoEdge ReplaceVertex(ProtoVertexId removed, ProtoVertexId survivor, int offset) =>
        this with
        {
            Start = Start == removed ? survivor : Start,
            End = End == removed ? survivor : End,
            StartDefinition = Start == removed ? StartDefinition + offset : StartDefinition,
            EndDefinition = End == removed ? EndDefinition + offset : EndDefinition,
        };
}

// A mutable working topology for contacts between two bodies, before their final B-rep entities are built.
internal sealed partial class ProtoTopologyManager
{
    private readonly double _captureDistance;
    private readonly double _contactTolerance;
    private readonly List<Vertex?> _vertices = [];
    private readonly List<ProtoVertexId> _activeVertices = [];
    private readonly List<ProtoEdge?> _edges = [];
    private readonly List<(ProtoVertexId Owner, ContactRegion3d Region)> _regions = [];
    private ContactRegion3d[] _declaredContacts = [];

    internal ProtoTopologyManager(double captureDistance, double contactTolerance = Brep.DefaultTolerance)
    {
        ValidateTolerance(captureDistance, nameof(captureDistance));
        ValidateTolerance(contactTolerance, nameof(contactTolerance));
        _captureDistance = captureDistance;
        _contactTolerance = contactTolerance;
    }

    internal ReadOnlySpan<ProtoVertexId> VertexIds => CollectionsMarshal.AsSpan(_activeVertices);

    internal ProtoVertexId AddVertex(Point3d position, double tolerance)
    {
        ValidatePosition(position, nameof(position));
        ValidateTolerance(tolerance, nameof(tolerance));
        var id = new ProtoVertexId(_vertices.Count);
        _vertices.Add(new(position, tolerance));
        _activeVertices.Add(id);
        return id;
    }

    internal (Point3d Position, double Tolerance, bool AbsorptionIsIncomplete) GetVertex(ProtoVertexId id)
    {
        var vertex = RequireVertex(id);
        return (vertex.Position, vertex.Tolerance, vertex.AbsorptionIsIncomplete);
    }

    internal ReadOnlySpan<ProtoVertexDefinition> GetDefinitions(ProtoVertexId id) =>
        CollectionsMarshal.AsSpan(RequireVertex(id).Definitions);

    // A loop occurs twice, once for each of its ends.
    internal ReadOnlySpan<ProtoEdgeId> GetIncidentEdges(ProtoVertexId id) =>
        CollectionsMarshal.AsSpan(RequireVertex(id).Edges);

    internal void SetDeclaredContacts(ReadOnlySpan<ContactRegion3d> contacts)
    {
        foreach (var contact in contacts)
            ValidateRegion(contact, nameof(contacts));
        _declaredContacts = contacts.ToArray();
    }

    internal ReadOnlySpan<ContactRegion3d> DeclaredContacts => _declaredContacts;

    internal void NoteRegion(ProtoVertexId id, ContactRegion3d region)
    {
        _ = RequireVertex(id);
        ValidateRegion(region, nameof(region));
        _regions.Add((id, region));
    }

    internal ProtoEdgeId AddEdge(ProtoEdge edge)
    {
        var (start, end) = ValidateEdge(edge);
        var id = new ProtoEdgeId(_edges.Count);
        _edges.Add(edge.OtherCurves.IsEmpty ? edge : edge with { OtherCurves = edge.OtherCurves.ToArray() });
        start?.Edges.Add(id);
        end?.Edges.Add(id);
        return id;
    }

    private (Vertex? Start, Vertex? End) ValidateEdge(ProtoEdge edge)
    {
        ValidateCurve(edge.Guide);
        ValidateCurve(edge.PrimaryCurve);
        ValidateTolerance(edge.Tolerance, nameof(edge));
        foreach (var other in edge.OtherCurves.Span)
            ValidateCurve(other);
        var start = edge.Start is { } a ? RequireVertex(a) : null;
        var end = edge.End is { } b ? RequireVertex(b) : null;
        ValidateEnd(start, edge.StartDefinition);
        ValidateEnd(end, edge.EndDefinition);
        return (start, end);

        static void ValidateCurve(ProtoEdgeCurve curve)
        {
            ArgumentNullException.ThrowIfNull(curve.Curve);
            if (!(curve.Interval.Length >= 0 && double.IsFinite(curve.Interval.Length)))
                throw new ArgumentOutOfRangeException(nameof(edge));
            if (curve.Definition is { } definition)
            {
                ValidateTolerance(definition.Tolerance, nameof(edge));
                ValidateTrim(definition.FirstTrim, curve.Interval);
                ValidateTrim(definition.SecondTrim, curve.Interval);
            }

            static void ValidateTrim(ICurve2d? trim, ParameterInterval range)
            {
                if (trim is not null && !(trim.DomainStart <= range.Min && range.Max <= trim.DomainEnd))
                    throw new ArgumentOutOfRangeException(nameof(edge), "A trim must cover the spatial curve's authored interval.");
            }
        }

        static void ValidateEnd(Vertex? vertex, int? definition)
        {
            if (definition is { } index && (vertex is null || (uint)index >= vertex.Definitions.Count))
                throw new ArgumentOutOfRangeException(nameof(edge));
        }
    }

    internal ProtoEdge GetEdge(ProtoEdgeId id) =>
        (uint)id.Index < _edges.Count && _edges[id.Index] is { } edge
            ? edge : throw new ArgumentOutOfRangeException(nameof(id));

    internal void RemoveEdge(ProtoEdgeId id)
    {
        var edge = GetEdge(id);
        DetachEdgeRelationships(id);
        if (edge.Start is { } start)
            RequireVertex(start).Edges.Remove(id);
        if (edge.End is { } end)
            RequireVertex(end).Edges.Remove(id);
        _edges[id.Index] = null;
    }

    internal void AddDefinition(ProtoVertexId id, ProtoVertexDefinition definition)
    {
        ValidatePosition(definition.Position, nameof(definition));
        ValidateTolerance(definition.Tolerance, nameof(definition));
        var vertex = RequireVertex(id);
        vertex.Definitions.Add(definition);
        var position = vertex.Definitions[0].Position;
        for (var i = 1; i < vertex.Definitions.Count; i++)
            position = Blend(position, vertex.Definitions[i].Position, 1d / (i + 1));
        vertex.Tolerance = Math.Max(vertex.Tolerance, definition.Tolerance);
        vertex.Place(position);
    }

    internal void AbsorbPoints(ProtoVertexId id, ReadOnlySpan<Point3d> points, bool complete)
    {
        var vertex = RequireVertex(id);
        vertex.AbsorptionIsIncomplete |= !complete;
        foreach (var point in points)
            vertex.AbsorbedPoints.Add(point);
        vertex.Place(vertex.Position);
    }

    internal ProtoVertexId? FindVertex(Point3d position, double tolerance, ContactRegion3d? region = null,
        CancellationToken cancellationToken = default)
    {
        ValidatePosition(position, nameof(position));
        ValidateTolerance(tolerance, nameof(tolerance));
        var incoming = region ?? ContactRegion3d.FromPoint(position, tolerance);
        ValidateRegion(incoming, nameof(region));
        cancellationToken.ThrowIfCancellationRequested();

        ProtoVertexId? closest = null;
        var nearestDistance = double.PositiveInfinity;
        foreach (var id in _activeVertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = RequireVertex(id);
            var distance = vertex.Position.OffsetFrom(position).Length;
            if (!(distance <= Math.Max(_captureDistance, vertex.Tolerance) && distance < nearestDistance))
                continue;

            var size = Math.Max(position.MaximumMagnitude, vertex.Position.MaximumMagnitude);
            var lower = distance * (1 - 4.440892098500628e-16);
            if (!CoincidenceTolerance.IsWithinCoincidence(lower, vertex.Tolerance, tolerance, size, _contactTolerance) &&
                !RegionMayCoincideWith(id, vertex, incoming) && !DeclaredContactHolds(position, vertex.Position))
                continue;

            closest = id;
            nearestDistance = distance;
        }
        return closest;
    }

    internal void CombineVertices(ProtoVertexId survivor, ProtoVertexId removed)
    {
        var keep = RequireVertex(survivor);
        var gone = RequireVertex(removed);
        if (survivor == removed)
            return;

        var offset = keep.Definitions.Count;
        var definitions = (long)gone.Definitions.Count + offset;
        if (definitions != 0)
            keep.Position = Blend(keep.Position, gone.Position, (double)gone.Definitions.Count / definitions);
        keep.Tolerance = Math.Max(keep.Tolerance, gone.Tolerance);
        keep.Definitions.AddRange(gone.Definitions);
        foreach (var (index, hull) in gone.AbsorbedCurves)
            keep.AbsorbedCurves.Add(index + offset, hull);
        keep.AbsorbedPoints.AddRange(gone.AbsorbedPoints);
        keep.AbsorptionIsIncomplete |= gone.AbsorptionIsIncomplete;
        keep.Place(keep.Position);

        foreach (var id in gone.Edges)
            _edges[id.Index] = GetEdge(id).ReplaceVertex(removed, survivor, offset);
        keep.Edges.AddRange(gone.Edges);

        for (var i = 0; i < _regions.Count; i++)
            if (_regions[i].Owner == removed)
                _regions[i] = (survivor, _regions[i].Region);
        _activeVertices.Remove(removed);
        _vertices[removed.Index] = null;
    }

    internal void CombineVerticesNotProvedApart(CancellationToken cancellationToken = default)
    {
        bool combined;
        do
        {
            cancellationToken.ThrowIfCancellationRequested();
            combined = false;
            for (var i = 0; i < _regions.Count;)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (owner, region) = _regions[i];
                if (FindOtherVertex(owner, region, cancellationToken) is not { } other)
                {
                    i++;
                    continue;
                }
                CombineVertices(owner, other);
                combined = true;
            }
        } while (combined);
    }

    private ProtoVertexId? FindOtherVertex(ProtoVertexId owner, ContactRegion3d region, CancellationToken cancellationToken)
    {
        var center = region.Axis.Start.Midpoint(region.Axis.End);
        foreach (var id in _activeVertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (id == owner)
                continue;
            var target = RequireVertex(id);
            if (target.Position.OffsetFrom(center).Length <= Math.Max(_captureDistance, target.Tolerance) &&
                RegionMayCoincideWith(id, target, region))
                return id;
        }
        return null;
    }

    private bool RegionMayCoincideWith(ProtoVertexId id, Vertex target, ContactRegion3d region)
    {
        if (region.MayCoincideWith(ContactRegion3d.FromPoint(target.Position, target.Tolerance), _contactTolerance))
            return true;
        foreach (var known in _regions)
            if (known.Owner == id && region.MayCoincideWith(known.Region, _contactTolerance))
                return true;
        return false;
    }

    private bool DeclaredContactHolds(Point3d first, Point3d second)
    {
        foreach (var contact in _declaredContacts)
            if (contact.Contains(first) && contact.Contains(second))
                return true;
        return false;
    }

    private Vertex RequireVertex(ProtoVertexId id) =>
        (uint)id.Index < _vertices.Count && _vertices[id.Index] is { } vertex
            ? vertex : throw new ArgumentOutOfRangeException(nameof(id));

    private static Point3d Blend(Point3d first, Point3d second, double fraction) =>
        new(double.Lerp(first.X, second.X, fraction), double.Lerp(first.Y, second.Y, fraction),
            double.Lerp(first.Z, second.Z, fraction));

    private static void ValidatePosition(Point3d position, string parameter)
    {
        if (!position.IsFinite)
            throw new ArgumentOutOfRangeException(parameter);
    }

    private static void ValidateTolerance(double tolerance, string parameter)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(parameter);
    }

    private static void ValidateRegion(ContactRegion3d region, string parameter)
    {
        ValidatePosition(region.Axis.Start, parameter);
        ValidatePosition(region.Axis.End, parameter);
        ValidateTolerance(region.Radius, parameter);
    }

    private sealed class Vertex(Point3d position, double tolerance)
    {
        internal Point3d Position = position;
        internal double Tolerance = tolerance;
        internal bool AbsorptionIsIncomplete;
        internal List<ProtoVertexDefinition> Definitions { get; } = [];
        internal List<ProtoEdgeId> Edges { get; } = [];
        internal List<Point3d> AbsorbedPoints { get; } = [];
        internal Dictionary<int, List<RoundedVector3d>> AbsorbedCurves { get; } = [];

        internal void Place(Point3d position)
        {
            Position = position;
            foreach (var point in AbsorbedPoints)
            {
                var upper = point == position ? 0 : (new RoundedVector3d(point) - new RoundedVector3d(position)).Length().High;
                if (double.IsFinite(upper))
                    Tolerance = Math.Max(Tolerance, upper);
                else
                    AbsorptionIsIncomplete = true;
            }
        }
    }
}
