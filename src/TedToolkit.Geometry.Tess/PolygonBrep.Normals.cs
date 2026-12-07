// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts Newell's normal, the degeneracy fallback, and vertex-plane deviation in query/poly.rs::PolyBrep::face_normal.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tess;

/// <summary>The oriented normal and planarity measurement for a polygon face.</summary>
/// <param name="Direction">The unit direction following the outer loop's winding.</param>
/// <param name="MaximumDeviation">The largest absolute vertex distance to the plane through the outer loop's first vertex.</param>
/// <param name="IsDegenerate">Whether the area normal vanished and a noncollinear triple supplied a fallback.</param>
public readonly record struct PolygonBrepFaceNormal(Vector3d Direction, double MaximumDeviation, bool IsDegenerate);

public sealed partial class PolygonBrep
{
    /// <summary>Evaluates a face's oriented area normal and vertex deviation, including for nonplanar polygons.</summary>
    /// <param name="face">The face index in this snapshot.</param>
    /// <param name="normal">The unit direction, deviation, and degeneracy on success.</param>
    /// <returns>True when the area or a noncollinear triple defines a unit normal.</returns>
    /// <remarks>The area sum follows the face's ordered loops. When it vanishes for a polygon, the query tries consecutive
    /// triples in loop order. The deviation can exceed the face's planarity tolerance.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    /// <exception cref="ArithmeticException">The deviation exceeds double precision.</exception>
    public bool TryGetFaceNormal(int face, out PolygonBrepFaceNormal normal)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        normal = default;
        var loops = Faces[face].Loops;
        var outerCount = loops[0].Length;
        var origin = ScaledVector3d.From(Vertices[loops[0][0]].OffsetFrom(default));
        var relative = new ScaledVector3d[loops.Sum(static loop => loop.Length)];
        var index = 0;
        foreach (var loop in loops)
            foreach (var vertex in loop)
                relative[index++] = ScaledVector3d.From(Vertices[vertex].OffsetFrom(default)).Subtract(origin);

        var threshold = ScaledNumber.From(1e-12);
        var area = AreaVector(relative);
        var length = area.Length;
        var degenerate = length.MagnitudeWithin(threshold);
        if (degenerate)
        {
            for (var i = 0; i < relative.Length && length.MagnitudeWithin(threshold); i++)
            {
                var a = relative[i];
                var b = relative[(i + 1) % relative.Length];
                var c = relative[(i + 2) % relative.Length];
                area = b.Subtract(a).Cross(c.Subtract(b));
                length = area.Length;
            }
            if (length.MagnitudeWithin(threshold))
                return false;
        }

        var direction = area.Unit(length);
        var axis = ScaledVector3d.From(direction);
        if ((degenerate || outerCount != relative.Length) &&
            AreaVector(relative.AsSpan(0, outerCount)).Dot(axis).Significand < 0)
        {
            direction = direction.Scale(-1);
            axis = ScaledVector3d.From(direction);
        }
        var deviation = 0d;
        if (relative.Length > 3)
            foreach (var point in relative)
                deviation = Math.Max(deviation, Math.Abs(point.Dot(axis).ToDouble()));
        if (!double.IsFinite(deviation))
            throw new ArithmeticException("The polygon's plane deviation exceeds the finite range.");
        normal = new(direction, deviation, degenerate);
        return true;
    }

    /// <summary>Creates a snapshot with the face's edge and vertex tolerances adjusted for its plane deviation.</summary>
    /// <remarks>When the deviation exceeds the face tolerance and is at most one hundred times that tolerance,
    /// raises each boundary edge use, its immediate radial successor, and each boundary vertex to at least twice
    /// the deviation. A face without a defined unit normal leaves the input unchanged.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face index is invalid.</exception>
    /// <exception cref="ArithmeticException">A plane deviation or adjusted tolerance exceeds the finite range.</exception>
    public PolygonBrep WithFaceDeviationTolerances(int face)
    {
        RequireIndex(face, Faces.Length, nameof(face));
        return WithFaceDeviationTolerances(face, face + 1);
    }

    private PolygonBrep WithFaceDeviationTolerances(int firstFace, int endFace)
    {
        ImmutableArray<double>.Builder? vertexTolerances = null;
        ImmutableArray<double>.Builder? edgeTolerances = null;
        for (var face = firstFace; face < endFace; face++)
        {
            var tolerance = Faces[face].Tolerance;
            if (tolerance == 0 || Faces[face].Loops is [[_, _, _]] || !TryGetFaceNormal(face, out var normal) ||
                normal.MaximumDeviation <= tolerance || normal.MaximumDeviation > 100 * tolerance)
                continue;

            var raised = 2 * normal.MaximumDeviation;
            if (!double.IsFinite(raised))
                throw new ArithmeticException("The adjusted polygon tolerance exceeds the finite range.");

            foreach (var (start, length) in _loopRanges[face])
                for (var i = start; i < start + length; i++)
                {
                    Raise(ref edgeTolerances, EdgeUseTolerances, i, raised);
                    var use = EdgeUses[i];
                    if (use.NextRadial is { } radial)
                        Raise(ref edgeTolerances, EdgeUseTolerances, radial, raised);
                    Raise(ref vertexTolerances, VertexTolerances, use.StartVertex, raised);
                }
        }
        return vertexTolerances is null && edgeTolerances is null ? this : new(this, Vertices, Faces,
            vertexTolerances?.ToImmutable() ?? VertexTolerances, _composites,
            edgeTolerances?.ToImmutable() ?? EdgeUseTolerances);

        static void Raise(ref ImmutableArray<double>.Builder? builder, ImmutableArray<double> original, int index, double value)
        {
            if ((builder is null ? original[index] : builder[index]) < value)
                (builder ??= original.ToBuilder())[index] = value;
        }
    }

    private static ScaledVector3d AreaVector(ReadOnlySpan<ScaledVector3d> vertices)
    {
        var area = default(ScaledVector3d);
        for (var i = 0; i < vertices.Length; i++)
            area = area.Add(vertices[i].Cross(vertices[(i + 1) % vertices.Length]));
        return area;
    }
}
