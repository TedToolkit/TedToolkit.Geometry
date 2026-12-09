// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts material_regions and region_contacts in solidcore-record/src/brep/part.rs.

using System.Collections.Immutable;
using System.Text.Json;

namespace TedToolkit.Geometry.Record;

/// <summary>The highest dimension of the boundary shared by two material regions.</summary>
public enum MaterialContactKind
{
    /// <summary>One or more boundary vertices.</summary>
    Vertex,
    /// <summary>One or more boundary edges.</summary>
    Edge,
    /// <summary>One or more boundary faces.</summary>
    Face,
}

/// <summary>Describes the greatest shared boundary dimension of two bounded material regions.</summary>
/// <param name="FirstRegion">The smaller index into the B-rep's region table.</param>
/// <param name="SecondRegion">The larger index into the B-rep's region table.</param>
/// <param name="Kind">The dimension of the contact.</param>
public readonly record struct MaterialRegionContact(int FirstRegion, int SecondRegion, MaterialContactKind Kind);

public sealed partial record BrepRecord
{
    /// <summary>Gets the indices of the bounded material regions in region table order.</summary>
    /// <returns>Indices into <see cref="Regions"/>.</returns>
    /// <exception cref="ArgumentException">The region table or one of its entries is missing.</exception>
    public ImmutableArray<int> GetMaterialRegionIndices()
    {
        Require(!Regions.IsDefault, "The region table must be present.");
        var material = ImmutableArray.CreateBuilder<int>();
        for (var index = 0; index < Regions.Length; index++)
        {
            var region = Regions[index];
            Require(region is not null, "A region table entry is missing.");
            if (!region.IsExterior && !region.IsVoid)
                material.Add(index);
        }
        return material.ToImmutable();
    }

    /// <summary>Gets the shared boundary dimension for every pair of touching material regions.</summary>
    /// <returns>Contacts sorted by their region table indices.</returns>
    /// <remarks>
    /// The query uses shared face and edge indices and coincident copies of edges and vertices.
    /// Copies match exact stored endpoint and interval bits. Edges also match their authored support and label.
    /// An edge with a valid native bare-line marker matches only a copy with the same marker kind and usable basis, when present.
    /// Nearby positions stay distinct.
    /// </remarks>
    /// <exception cref="ArgumentException">The record has invalid structure.</exception>
    public ImmutableArray<MaterialRegionContact> GetMaterialRegionContacts()
    {
        ValidateStructure();
        var material = GetMaterialRegionIndices();
        if (material.Length < 2)
            return [];

        var faces = new List<int>?[Faces.Length];
        var edges = new List<int>?[Edges.Length];
        var vertices = new HashSet<int>?[Vertices.Length];
        foreach (var region in material)
            foreach (var shellUse in Regions[region].Shells)
            {
                var shell = Shells[shellUse.Shell];
                if (shell.Vertex is int isolated)
                    (vertices[isolated] ??= []).Add(region);
                foreach (var edge in shell.WireEdges)
                    Mark(edges, edge, region);
                foreach (var side in shell.Faces)
                {
                    if (!Mark(faces, side.Face, region))
                        continue;
                    foreach (var index in Faces[side.Face].Loops)
                    {
                        var loop = Loops[index];
                        if (loop.Vertex is int point)
                            (vertices[point] ??= []).Add(region);
                        foreach (var trim in loop.Trims)
                            if (trim.Edge is int edge)
                                Mark(edges, edge, region);
                            else if (trim.SingularVertex is int collapsed)
                                (vertices[collapsed] ??= []).Add(region);
                    }
                }
            }

        var pairs = new Dictionary<(int First, int Second), MaterialContactKind>();
        foreach (var owners in faces)
            if (owners is not null)
                AddPairs(owners, MaterialContactKind.Face);
        var edgeCopies = new Dictionary<MaterialEdgeKey, List<(EdgeRecord Edge, HashSet<int> Owners)>>();
        for (var index = 0; index < edges.Length; index++)
        {
            if (edges[index] is not { } owners)
                continue;
            var edge = Edges[index];
            if (edge.StartVertex is int startVertex)
                (vertices[startVertex] ??= []).UnionWith(owners);
            if (edge.EndVertex is int endVertex)
                (vertices[endVertex] ??= []).UnionWith(owners);

            if (edge.StartVertex is not int start || edge.EndVertex is not int end)
            {
                AddPairs(owners, MaterialContactKind.Edge);
                continue;
            }

            // A bounded affine spline can carry a native line without retaining its basis in the spline controls.
            SegmentRecord? lineBasis = null;
            var isBareLine = edge.NativeCarrier is { Kind: NativeEdgeCarrierKind.BareLine } native &&
                native.TryRead(edge, out lineBasis);
            var key = new MaterialEdgeKey(PointBits(Vertices[start].Point), PointBits(Vertices[end].Point),
                BitConverter.DoubleToInt64Bits(edge.Start), BitConverter.DoubleToInt64Bits(edge.End), isBareLine, lineBasis);
            if (!edgeCopies.TryGetValue(key, out var copies))
                edgeCopies.Add(key, copies = []);
            var match = copies.FindIndex(copy => copy.Edge.CurveLabel == edge.CurveLabel &&
                SameSupport(copy.Edge.Curve, edge.Curve));
            if (match >= 0)
                copies[match].Owners.UnionWith(owners);
            else
                copies.Add((edge, [.. owners]));
        }
        foreach (var copies in edgeCopies.Values)
            foreach (var copy in copies)
                AddPairs(copy.Owners, MaterialContactKind.Edge);

        var vertexCopies = new Dictionary<MaterialPointKey, HashSet<int>>();
        for (var index = 0; index < vertices.Length; index++)
            if (vertices[index] is { } owners)
            {
                var key = PointBits(Vertices[index].Point);
                if (vertexCopies.TryGetValue(key, out var copies))
                    copies.UnionWith(owners);
                else
                    vertexCopies.Add(key, owners);
            }
        foreach (var owners in vertexCopies.Values)
            AddPairs(owners, MaterialContactKind.Vertex);

        return [.. pairs.OrderBy(pair => pair.Key).Select(pair => new MaterialRegionContact(
            pair.Key.First, pair.Key.Second, pair.Value))];

        static bool Mark(List<int>?[] table, int index, int owner)
        {
            var list = table[index] ??= [];
            if (list.Count > 0 && list[^1] == owner)
                return false;
            list.Add(owner);
            return true;
        }

        // Each dimension is visited once, in descending order of precedence.
        void AddPairs(IReadOnlyCollection<int> owners, MaterialContactKind kind)
        {
            if (owners.Count < 2)
                return;
            var indices = owners as List<int> ?? owners.ToList();
            for (var i = 0; i < indices.Count; i++)
                for (var j = i + 1; j < indices.Count; j++)
                {
                    var (a, b) = (indices[i], indices[j]);
                    pairs.TryAdd(a < b ? (a, b) : (b, a), kind);
                }
        }
    }

    private static bool SameSupport(CurveRecord a, CurveRecord b) => a == b || ((a, b) switch
    {
        (SplineCurveRecord left, SplineCurveRecord right) => left.Degree == right.Degree &&
            left.Knots.AsSpan().SequenceEqual(right.Knots.AsSpan()) && left.Controls.AsSpan().SequenceEqual(right.Controls.AsSpan()) &&
            left.Weights.AsSpan().SequenceEqual(right.Weights.AsSpan()),
        (HomogeneousSplineCurveRecord left, HomogeneousSplineCurveRecord right) => left.Degree == right.Degree &&
            left.Knots.AsSpan().SequenceEqual(right.Knots.AsSpan()) && left.Controls.AsSpan().SequenceEqual(right.Controls.AsSpan()),
        (PolylineRecord left, PolylineRecord right) => left.Points.AsSpan().SequenceEqual(right.Points.AsSpan()),
        (SurfaceIntersectionCurveRecord left, SurfaceIntersectionCurveRecord right) => JsonElement.DeepEquals(
            JsonSerializer.SerializeToElement<CurveRecord>(left), JsonSerializer.SerializeToElement<CurveRecord>(right)),
        _ => false,
    });

    private static MaterialPointKey PointBits(Coordinate3 point) => new(
        BitConverter.DoubleToInt64Bits(point.X), BitConverter.DoubleToInt64Bits(point.Y), BitConverter.DoubleToInt64Bits(point.Z));

    private readonly record struct MaterialPointKey(long X, long Y, long Z);

    private readonly record struct MaterialEdgeKey(MaterialPointKey Start, MaterialPointKey End,
        long StartParameter, long EndParameter, bool IsBareLine, SegmentRecord? LineBasis);
}
