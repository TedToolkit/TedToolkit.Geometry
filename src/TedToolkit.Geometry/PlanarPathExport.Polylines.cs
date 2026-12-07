// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the polyline run rules in SolidCore's prism/arc_conversion.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public static partial class PlanarPathExport
{
    private static ImmutableArray<PlanarPathShape> BuildPolylines(ReadOnlySpan<PlanarProfileSegment> segments, bool closed,
        PlanarPathEncoding writer)
    {
        var output = new PolylineWriter();
        for (var i = 0; i < segments.Length; i++)
        {
            var piece = new PieceLocation(i, segments.Length);
            var segment = segments[i];
            if (WritesAsOnePoint(segment, writer))
            {
                output.SkipEncodedPoint(segment.Start, segment.End);
                continue;
            }
            if (segment is ProfileLine line)
            {
                _ = Exact(line, piece, writer);
                output.Edge(line.Start, line.End, 0);
                continue;
            }
            if (segment is ProfileArc arc && Math.Abs(arc.SweepRadians) < Math.Tau &&
                TryPackArc(arc, writer, output))
                continue;
            output.Shape(Exact(segment, piece, writer));
        }
        return output.Finish(closed, writer);
    }

    private static bool WritesAsOnePoint(PlanarProfileSegment segment, PlanarPathEncoding writer) =>
        segment switch
        {
            ProfileLine line => HasOneEncodedPoint([line.Start, line.End], writer),
            ProfileConic conic => HasOneEncodedPoint([conic.Start, conic.Apex, conic.End], writer),
            ProfileBezier bezier => HasOneEncodedPoint(bezier.Controls.AsSpan(), writer),
            _ => false,
        };

    private static bool HasOneEncodedPoint(ReadOnlySpan<Point2d> support, PlanarPathEncoding writer)
    {
        var first = support[0];
        if (EncodedPoint(first, writer) is not { } written)
            return false;
        var distinct = false;
        foreach (var point in support[1..])
        {
            if (EncodedPoint(point, writer) != written)
                return false;
            distinct |= point != first;
        }
        return distinct;
    }

    private static bool TryPackArc(ProfileArc arc, PlanarPathEncoding writer, PolylineWriter output)
    {
        var begin = arc.Start;
        var end = arc.End;
        var sweep = arc.SweepRadians;
        if (Math.Abs(sweep) <= Math.PI)
        {
            if (GetBulge(sweep) is not { } bulge || !CanPack(begin, end, bulge, arc, sweep, writer))
                return false;
            output.Edge(begin, end, bulge);
            return true;
        }
        // Certify both halves before changing the output run.
        var middleAngle = arc.StartAngleRadians + sweep * .5;
        if (middleAngle == arc.StartAngleRadians || middleAngle == arc.StartAngleRadians + sweep ||
            GetBulge(sweep * .5) is not { } splitBulge)
            return false;
        var middle = arc.PointAtAngle(middleAngle);
        if (!CanPack(begin, middle, splitBulge, arc, sweep * .5, writer) ||
            !CanPack(middle, end, splitBulge, arc, sweep * .5, writer))
            return false;
        output.Reserve(2 + (output.End is { } previous && previous != begin ? 1 : 0));
        output.Edge(begin, middle, splitBulge);
        output.Edge(middle, end, splitBulge);
        return true;
    }

    private static double? GetBulge(double sweep)
    {
        var bulge = Math.Abs(sweep) == Math.PI ? Math.Sign(sweep) : Math.Tan(sweep * .25);
        return Math.Abs(bulge) is > 0 and <= 1 ? bulge : null;
    }

    private static bool CanPack(Point2d start, Point2d end, double bulge, ProfileArc arc, double sweep, PlanarPathEncoding writer)
    {
        if (!double.IsNormal(arc.Radius) || Math.Sign(bulge) != Math.Sign(sweep) || Math.Abs(sweep) > Math.PI ||
            !ProveBulgeSupport(start, end, bulge, arc.Center, arc.Radius) ||
            PlanarGeometry.ReadBulgedArc(new(start, bulge), end) is null)
            return false;
        return EncodedPoint(start, writer) is { } a && EncodedPoint(end, writer) is { } b && a != b &&
            Encode(bulge, writer.Dimensionless) is { } w && w != 0;
    }

    private sealed class PolylineWriter
    {
        private readonly ImmutableArray<PlanarPathShape>.Builder _shapes = ImmutableArray.CreateBuilder<PlanarPathShape>();
        private readonly List<BulgedPathVertex> _run = [];
        private int _vertices;
        private bool _uninterrupted = true;
        private (Point2d Start, Point2d End)? _lead;
        private int _zeroSuffixStart;
        private bool _zeroSuffixDirty;
        internal Point2d? End { get; private set; }

        internal void Reserve(int count)
        {
            if (_vertices + count > MaximumPathItems)
                throw new PlanarPathExportException("The polyline vertex budget is exceeded.");
        }

        private void AddVertex(BulgedPathVertex vertex)
        {
            Reserve(1);
            _vertices++;
            _run.Add(vertex);
        }

        internal void Edge(Point2d start, Point2d end, double bulge)
        {
            if (End is { } previous && previous != start)
            {
                Flush(false);
                _uninterrupted = false;
            }
            else if (_run.Count == 0 && _lead is { } lead && lead.End != start)
                _uninterrupted = false;
            var zeroStraight = start == end && bulge == 0;
            if (!zeroStraight)
                MaterializeZeroSuffix();
            AddVertex(new(start, bulge));
            End = end;
            if (!zeroStraight)
                _zeroSuffixStart = _run.Count;
        }

        internal void SkipEncodedPoint(Point2d start, Point2d end)
        {
            if (End == start)
            {
                var shiftsSuffix = _zeroSuffixStart < _run.Count;
                _zeroSuffixDirty |= shiftsSuffix;
                End = end;
                if (shiftsSuffix && _zeroSuffixStart == 0 && _uninterrupted && _shapes.Count == 0)
                    ExtendLead(start, end);
            }
            else if (End is null && _uninterrupted && _run.Count == 0 && _shapes.Count == 0)
                ExtendLead(start, end);
            else
                _uninterrupted = false;
        }

        private void ExtendLead(Point2d start, Point2d end)
        {
            if (_lead is not { } lead)
                _lead = (start, end);
            else if (lead.End == start)
                _lead = (lead.Start, end);
            else
            {
                _uninterrupted = false;
                _lead = null;
            }
        }

        private void MaterializeZeroSuffix()
        {
            if (!_zeroSuffixDirty || End is not { } end)
                return;
            // Shift each trailing authored zero-length vertex once, after all adjoining slivers.
            for (var i = _zeroSuffixStart; i < _run.Count; i++)
                _run[i] = new(end, 0);
            _zeroSuffixDirty = false;
        }

        internal void Shape(PlanarPathShape shape)
        {
            Flush(false);
            _uninterrupted = false;
            AddShape(shape);
        }

        internal ImmutableArray<PlanarPathShape> Finish(bool closed, PlanarPathEncoding writer)
        {
            MaterializeZeroSuffix();
            Flush(closed && CanClose(writer));
            return _shapes.ToImmutable();
        }

        private bool CanClose(PlanarPathEncoding writer)
        {
            if (!_uninterrupted || _run.Count < 2)
                return false;
            var start = _run[0].Point;
            if (End != start && !(_lead is { } lead && lead.End == start && lead.Start == End))
                return false;
            // A closing flag cannot encode a duplicate closing edge.
            return EncodedPoint(start, writer) is { } first &&
                EncodedPoint(_run[^1].Point, writer) is { } last && first != last;
        }

        private void Flush(bool closed)
        {
            if (End is not { } end)
                return;
            MaterializeZeroSuffix();
            if (!closed)
                AddVertex(new(end, 0));
            AddShape(new PlanarPathShape.Polyline([.. _run], closed));
            _run.Clear();
            End = null;
            _zeroSuffixStart = 0;
        }

        private void AddShape(PlanarPathShape shape)
        {
            if (_shapes.Count == MaximumPathItems)
                throw new PlanarPathExportException("The output shape budget is exceeded.");
            _shapes.Add(shape);
        }
    }
}
