// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sampled boundary and chord distance in solidcore/src/hlr/trim.rs.

namespace TedToolkit.Geometry;

internal sealed class OrthographicTrimBoundary(OrthographicTrimBoundary.SampledEdge[] edges)
{
    internal const int DefaultSamples = 256;
    internal const int MaximumSamples = 4096;

    internal double ChordError { get; } = edges.Max(edge => edge.ChordError);

    internal bool IsNear(Point3d point, double tolerance)
    {
        var reach = 2 * ChordError + tolerance;
        var squared = reach * reach;
        foreach (var edge in edges)
            if (edge.IsNear(point, reach, squared))
                return true;
        return false;
    }

    internal sealed class SampledEdge
    {
        private readonly Chord[] _chords;
        private readonly ChordNode _root;

        internal SampledEdge(BrepEdge edge, int samples, CancellationToken cancellationToken)
        {
            var curve = edge.Curve;
            var range = edge.Interval;
            var breaks = ReadBreaks(curve, range);
            // All subdivisions of a straight span give the same point-to-segment distance.
            var straight = curve is Line3d or LineSegment3d or Polyline3d;
            var divisions = straight ? 1 : samples;
            _chords = new Chord[checked((breaks.Length - 1) * divisions)];
            var next = 0;
            var error = 0d;
            for (var span = 1; span < breaks.Length; span++)
            {
                var a = breaks[span - 1];
                var b = breaks[span];
                var t = a;
                var previous = curve.Evaluate(t, SplineKnotSide.Right);
                for (var i = 1; i <= divisions; i++)
                {
                    if ((next & 255) == 0)
                        cancellationToken.ThrowIfCancellationRequested();
                    var u = i == divisions ? b : double.Lerp(a, b, i / (double)divisions);
                    var point = curve.Evaluate(u, i == divisions ? SplineKnotSide.Left : SplineKnotSide.Right);
                    var chord = _chords[next++] = new(previous, point);
                    if (!point.IsFinite || !previous.IsFinite)
                        throw new ArithmeticException("An orthographic trim boundary exceeds available precision.");
                    if (!straight)
                        error = Math.Max(error, chord.DistanceSquared(curve.Evaluate(double.Lerp(t, u, .5))));
                    (t, previous) = (u, point);
                }
            }
            ChordError = Math.Sqrt(error);
            if (!double.IsFinite(ChordError))
                throw new ArithmeticException("An orthographic trim chord exceeds available precision.");
            _root = Build(0, _chords.Length);
        }

        internal double ChordError { get; }

        internal bool IsNear(Point3d point, double tolerance, double squared) => Near(_root, point, tolerance, squared);

        private ChordNode Build(int start, int end)
        {
            if (end - start > 8)
            {
                var middle = start + (end - start) / 2;
                var left = Build(start, middle);
                var right = Build(middle, end);
                return new(left.Bounds.Union(right.Bounds), start, end, left, right);
            }
            var bounds = Bounds3d.Empty;
            for (var i = start; i < end; i++)
                bounds = bounds.Include(_chords[i].Start).Include(_chords[i].End);
            return new(bounds, start, end, null, null);
        }

        private bool Near(ChordNode node, Point3d point, double tolerance, double squared)
        {
            if (!node.Bounds.Contains(point, tolerance))
                return false;
            if (node.Left is { } left && node.Right is { } right)
                return Near(left, point, tolerance, squared) || Near(right, point, tolerance, squared);
            for (var i = node.Start; i < node.End; i++)
                if (_chords[i].DistanceSquared(point) <= squared)
                    return true;
            return false;
        }

        private static double[] ReadBreaks(ICurve3d curve, ParameterInterval range)
        {
            var angle = curve switch
            {
                Circle3d or CircularArc3d or Ellipse3d => range.Length,
                EllipticalArc3d arc => Math.Abs(arc.SweepRadians) * range.Length,
                _ => 0,
            };
            if (angle > 0)
            {
                var count = Math.Max(1, (int)Math.Ceiling(angle / (Math.PI / 8)));
                var breaks = new double[count + 1];
                for (var i = 0; i <= count; i++)
                    breaks[i] = range.Evaluate(i / (double)count);
                return breaks;
            }

            ReadOnlySpan<double> knots = curve switch
            {
                BSplineCurve spline => spline.Knots,
                HomogeneousBSplineCurve spline => spline.Knots,
                CompositeCurve3d composite => composite.GetKnots(range),
                CurveOnSurface trace => trace.GetBreaks(range).Select(site => site.Parameter).ToArray(),
                Polyline3d polyline => [.. Enumerable.Range(1, Math.Max(0, polyline.Points.Length - 2)).Select(i => (double)i)],
                _ => [],
            };
            var result = new List<double> { range.Min };
            foreach (var knot in knots)
                if (result[^1] < knot && knot < range.Max)
                    result.Add(knot);
            result.Add(range.Max);
            return result.ToArray();
        }

        private sealed record ChordNode(Bounds3d Bounds, int Start, int End, ChordNode? Left, ChordNode? Right);

        private readonly record struct Chord(Point3d Start, Point3d End)
        {
            internal double DistanceSquared(Point3d point)
            {
                var vector = End.OffsetFrom(Start);
                var length = vector.LengthSquared;
                var fraction = length > 0 ? Math.Clamp(point.OffsetFrom(Start).Dot(vector) / length, 0, 1) : 0;
                return point.OffsetFrom(Start.Along(vector, fraction)).LengthSquared;
            }
        }
    }
}

internal sealed record PlacedOrthographicTrims(OrthographicTrimBoundary?[] Faces, Transform3d Transform)
{
    internal Point3d ToDefinition(Point3d point)
    {
        var offset = point.OffsetFrom(Transform.Origin);
        return new(offset.Dot(Transform.XAxis), offset.Dot(Transform.YAxis), offset.Dot(Transform.ZAxis));
    }
}

public sealed partial class Brep
{
    internal OrthographicTrimBoundary?[] SampleOrthographicTrims(int samples, CancellationToken cancellationToken)
    {
        var edges = new OrthographicTrimBoundary.SampledEdge?[_edges.Length];
        var faces = new OrthographicTrimBoundary?[_faces.Length];
        for (var face = 0; face < _faces.Length; face++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var boundary = new List<OrthographicTrimBoundary.SampledEdge>();
            foreach (var id in GetFaceBoundary(_faces[face]).Edges)
            {
                var edge = GetEdge(id);
                if (edge.Interval.Length > 0)
                    boundary.Add(edges[id.Index] ??= new(edge, samples, cancellationToken));
            }
            if (boundary.Count > 0)
                faces[face] = new(boundary.ToArray());
        }
        return faces;
    }
}
