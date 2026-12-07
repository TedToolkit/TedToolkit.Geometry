// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/section_reach.rs.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Classifies an offset section edge after removing depths with material on both sides.</summary>
public enum SectionJogEdgeKind
{
    /// <summary>The whole edge remains.</summary>
    Kept,
    /// <summary>The whole edge is covered within tolerance.</summary>
    Omitted,
    /// <summary>Only portions of the edge remain.</summary>
    Clipped,
}

/// <summary>The remaining depth intervals of an offset section edge.</summary>
/// <param name="Kind">How much of the edge remains.</param>
/// <param name="KeptDepths">The remaining depths, in increasing order.</param>
public readonly record struct SectionJogEdge(SectionJogEdgeKind Kind, ReadOnlyMemory<ParameterInterval> KeptDepths);

/// <summary>Measures the depth and material coverage of offset section cuts.</summary>
/// <remarks>A cutting frame uses X along its leg, Y along its depth, and Z toward the retained side.</remarks>
public static partial class SectionCutGeometry
{
    /// <summary>Gets the half width of an axis-aligned box projected onto a unit direction.</summary>
    /// <param name="halfSizes">The three nonnegative half lengths of the box.</param>
    /// <param name="axis">The unit projection direction.</param>
    public static double GetBoxReach(Vector3d halfSizes, Vector3d axis) =>
        halfSizes.Dot(new(Math.Abs(axis.X), Math.Abs(axis.Y), Math.Abs(axis.Z)));

    /// <summary>Gets the lowest signed height of a box above the cutting plane.</summary>
    public static double GetLowestBoxHeight(Frame3d cut, Point3d center, Vector3d halfSizes) =>
        center.OffsetFrom(cut.Origin).Dot(cut.ZAxis) - GetBoxReach(halfSizes, cut.ZAxis);

    /// <summary>Gets the interval of depths an axis-aligned box occupies along Y of the cutting frame.</summary>
    public static ParameterInterval GetBoxDepths(Frame3d cut, Point3d center, Vector3d halfSizes)
    {
        var depth = GetDepth(cut, center);
        var reach = GetBoxReach(halfSizes, cut.YAxis);
        return new(depth - reach, depth + reach);
    }

    /// <summary>Gets the signed depth of a point along Y from the origin of the cutting frame.</summary>
    public static double GetDepth(Frame3d cut, Point3d point) => point.OffsetFrom(cut.Origin).Dot(cut.YAxis);

    /// <summary>Tests whether a face lies in the cutting plane and faces out of the retained side.</summary>
    public static bool FacesOutOf(Frame3d cut, Frame3d face, double tolerance)
    {
        var normal = cut.ZAxis;
        return face.ZAxis.Dot(normal) <= -(1 - 1e-9) && Math.Abs(face.Origin.OffsetFrom(cut.Origin).Dot(normal)) <= tolerance;
    }

    /// <summary>Tests whether a point lies past the jog midpoint toward the next leg, measured along X.</summary>
    public static bool IsPastJogMidpoint(Frame3d jog, Point3d nextLeg, Point3d point) =>
        point.OffsetFrom(jog.Origin).Dot(jog.XAxis) > .5 * nextLeg.OffsetFrom(jog.Origin).Dot(jog.XAxis);

    /// <summary>Gets the depths at the original endpoints of an edge, retaining its traversal order.</summary>
    /// <returns>True if the endpoint depths differ by more than the tolerance.</returns>
    public static bool TryGetEdgeDepths(Frame3d first, LineSegment3d edge, double tolerance, out (double Start, double End) depths)
    {
        var start = GetDepth(first, edge.Start);
        var end = GetDepth(first, edge.End);
        var present = Math.Abs(end - start) > tolerance;
        depths = present ? (start, end) : default;
        return present;
    }

    /// <summary>Gets the depth intervals where straight sides of a face lie along the jog.</summary>
    /// <param name="face">The frame used by the material sides.</param>
    /// <param name="sides">The straight material boundaries in the face's UV coordinates.</param>
    /// <param name="jogPoint">A point on the jog at the edge of the face.</param>
    /// <param name="first">The frame that defines the reference depth.</param>
    /// <param name="tolerance">The maximum horizontal deviation of either side endpoint from the jog.</param>
    public static ParameterInterval[] GetJogMaterialSpans(Frame3d face, ReadOnlySpan<(Point2d Start, Point2d End)> sides,
        Point3d jogPoint, Frame3d first, double tolerance)
    {
        var x = jogPoint.OffsetFrom(face.Origin).Dot(face.XAxis);
        var shift = GetDepth(first, face.Origin);
        var result = new List<ParameterInterval>();
        foreach (var (start, end) in sides)
            if (Math.Abs(start.X - x) <= tolerance && Math.Abs(end.X - x) <= tolerance)
                result.Add(new(start.Y + shift, end.Y + shift));
        return result.ToArray();
    }

    /// <summary>Shifts depths relative to the first frame to depths relative to a parallel frame.</summary>
    public static ParameterInterval[] RebaseDepths(Frame3d first, Frame3d other, ReadOnlySpan<ParameterInterval> spans)
    {
        var shift = GetDepth(first, other.Origin);
        var result = new ParameterInterval[spans.Length];
        for (var i = 0; i < spans.Length; i++)
            result[i] = new(spans[i].Min - shift, spans[i].Max - shift);
        return result;
    }

    /// <summary>Positions a family of parallel lines midway in the widest gap between projected vertex phases.</summary>
    /// <param name="normal">The unit two-dimensional direction perpendicular to the lines.</param>
    /// <param name="vertices">The finite or nonfinite outline vertices. Nonfinite phases are ignored.</param>
    /// <param name="spacing">The finite positive distance between successive lines.</param>
    /// <returns>The phase anchor on the normal ray, or the origin if no finite phase exists. Equal gaps favor the last gap.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The spacing is not positive and finite.</exception>
    public static Point2d GetHatchAnchor(Vector2d normal, ReadOnlySpan<Point2d> vertices, double spacing)
    {
        if (!(spacing > 0 && double.IsFinite(spacing)))
            throw new ArgumentOutOfRangeException(nameof(spacing));
        var phases = new List<double>(vertices.Length);
        foreach (var vertex in vertices)
        {
            var phase = Modulo(normal.Dot(vertex.OffsetFrom(default)), spacing);
            if (double.IsFinite(phase))
                phases.Add(phase);
        }
        if (phases.Count == 0)
            return default;
        phases.Sort();
        var largest = double.NegativeInfinity;
        var anchor = 0d;
        for (var i = 0; i < phases.Count; i++)
        {
            var start = phases[i];
            var gap = i + 1 < phases.Count ? phases[i + 1] - start : spacing - start + phases[0];
            if (gap >= largest)
            {
                largest = gap;
                // Work in phase space even when start + gap would exceed the finite range.
                var half = gap / 2;
                anchor = half >= spacing - start ? half - (spacing - start) : start + half;
            }
        }
        return new(normal.X * anchor, normal.Y * anchor);

        static double Modulo(double value, double period)
        {
            var remainder = value % period;
            return remainder < 0 ? remainder + period : remainder;
        }
    }

    /// <summary>Forms the sorted union of the spans, bridging gaps at or below the tolerance.</summary>
    public static ParameterInterval[] UniteDepths(ReadOnlySpan<ParameterInterval> spans, double tolerance)
    {
        var sorted = spans.ToArray();
        Array.Sort(sorted, static (a, b) => a.Min.CompareTo(b.Min));
        var count = 0;
        foreach (var span in sorted)
        {
            if (count > 0 && span.Min <= sorted[count - 1].Max + tolerance)
            {
                var previous = sorted[count - 1];
                sorted[count - 1] = new(previous.Min, Math.Max(span.Max, previous.Max));
            }
            else
                sorted[count++] = span;
        }
        return count == sorted.Length ? sorted : sorted[..count];
    }

    /// <summary>Intersects two sorted unions of depth spans, omitting point-only contacts.</summary>
    public static ParameterInterval[] SharedDepths(ReadOnlySpan<ParameterInterval> first, ReadOnlySpan<ParameterInterval> second)
    {
        var result = new List<ParameterInterval>();
        var i = 0;
        var j = 0;
        while (i < first.Length && j < second.Length)
        {
            var a = first[i];
            var b = second[j];
            var start = Math.Max(a.Min, b.Min);
            var end = Math.Min(a.Max, b.Max);
            if (start < end)
                result.Add(new(start, end));
            if (a.Max <= b.Max)
                i++;
            else
                j++;
        }
        return result.ToArray();
    }

    /// <summary>Subtracts sorted covered intervals from a depth span and discards gaps no larger than the tolerance.</summary>
    public static ParameterInterval[] UncoveredDepths(ParameterInterval span, ReadOnlySpan<ParameterInterval> covered,
        double tolerance)
    {
        var cursor = span.Min;
        var result = new List<ParameterInterval>();
        foreach (var block in covered)
        {
            if (block.Min >= span.Max)
                break;
            if (block.Max <= span.Min)
                continue;
            if (block.Min > cursor + tolerance)
                result.Add(new(cursor, block.Min));
            cursor = Math.Max(cursor, block.Max);
        }
        if (span.Max > cursor + tolerance)
            result.Add(new(cursor, span.Max));
        return result.ToArray();
    }

    /// <summary>Limits a leg's depth span to the contact intervals of a trimmed face when supplied.</summary>
    /// <param name="edge">The full depth span of the edge.</param>
    /// <param name="tolerance">The gap size that may join contacts on the same side.</param>
    /// <param name="trimmedFace">The measured contact depths. Null indicates a leg with full contact along the edge.</param>
    public static ParameterInterval[] GetLegMaterial(ParameterInterval edge, double tolerance,
        ReadOnlyMemory<ParameterInterval>? trimmedFace = null) =>
        trimmedFace is { } spans ? SharedDepths([edge], UniteDepths(spans.Span, tolerance)) : [edge];

    /// <summary>Gets the depth intervals supported by material before and after the same jog.</summary>
    /// <param name="sides">Each material interval and whether its leg comes after the jog.</param>
    /// <param name="tolerance">The gap size that may join contacts on each side.</param>
    public static ParameterInterval[] GetTwoSidedMaterial(ReadOnlySpan<(bool After, ParameterInterval Depths)> sides, double tolerance)
    {
        var before = new List<ParameterInterval>();
        var after = new List<ParameterInterval>();
        foreach (var leg in sides)
            (leg.After ? after : before).Add(leg.Depths);
        return SharedDepths(UniteDepths(CollectionsMarshal.AsSpan(before), tolerance),
            UniteDepths(CollectionsMarshal.AsSpan(after), tolerance));
    }

    /// <summary>Clips an edge against the sorted depths where there is material on both sides.</summary>
    public static SectionJogEdge ClipJogEdge(ParameterInterval edge, ReadOnlySpan<ParameterInterval> covered, double tolerance)
    {
        var kept = UncoveredDepths(edge, covered, tolerance);
        var kind = kept.Length == 0 ? SectionJogEdgeKind.Omitted :
            kept.Length == 1 && kept[0] == edge ? SectionJogEdgeKind.Kept : SectionJogEdgeKind.Clipped;
        return new(kind, kept);
    }
}
