// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts adaptive sampling from ssi/src/coincide.rs and the chart clipping in ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static List<(double T, FieldPoint Point)> SampleIntersectionSection(Func<double, FieldPoint> read,
        double size, CancellationToken cancellationToken)
    {
        var left = read(0);
        var right = read(1);
        var maxStep = .02 * size;
        var maxSag = maxStep * .01 / 8;
        var output = new List<(double T, FieldPoint Point)> { (0, left) };
        var work = new Stack<(double Start, FieldPoint A, double End, FieldPoint B, int Depth)>();
        work.Push((0, left, 1, right, 0));
        while (work.TryPop(out var part))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var t = double.Lerp(part.Start, part.End, .5);
            var mid = read(t);
            var chord = part.B.Point.OffsetFrom(part.A.Point);
            var sag = mid.Point.OffsetFrom(part.A.Point.Along(chord, .5)).Length;
            var chordLength = chord.Length;
            var shortSpan = part.Depth > 0 && chordLength <= maxSag && sag <= maxSag;
            if (part.Depth < 4 && !shortSpan || part.Depth < 16 && (chordLength > maxStep || sag > maxSag))
            {
                work.Push((t, mid, part.End, part.B, part.Depth + 1));
                work.Push((part.Start, part.A, t, mid, part.Depth + 1));
            }
            else
            {
                output.Add((part.End, part.B));
            }
        }
        return output;
    }

    private readonly record struct FieldPoint(Point3d Point, Point2d Parameters);

    private sealed partial class ImplicitPairTracer
    {
        private bool ClipSection(BSplineSurface cell, SplineImplicitSection section)
        {
            var range = section.SweepInterval;
            FieldPoint Read(double t) => ReadPoint(cell, section.Evaluate(range.Evaluate(t)));
            var nodes = SampleIntersectionSection(Read, _settings.Size, cancellationToken);
            if (_clipSites.Length > 0)
                AddClipStations(cell, section, Read, nodes);
            return ClipPlacedRun(nodes, Read, !section.IsTangent);
        }

        private bool ClipConnector(BSplineSurface cell, Point2d start, Point2d end, SurfaceIntersectionSample exit)
        {
            FieldPoint Read(double t) => ReadPoint(cell, start.Along(end.OffsetFrom(start), t));
            if (!TryTrimTransition(Read, 0, 1, entering: true, exit, out var boundary))
                return false;
            if (boundary.Point.OffsetFrom(exit.Point).Length <= _settings.Link)
                return true;
            SurfaceIntersectionTracePoint[] piece = [new(boundary, 0, 0), new(exit, 0, 0)];
            Orient(piece, exit);
            _arcs.Add(piece);
            return true;
        }

        private bool ClipPlacedRun(List<(double T, FieldPoint Point)> nodes, Func<double, FieldPoint> read, bool orient)
        {
            var run = new List<SurfaceIntersectionTracePoint>();
            double? previousT = null;
            SurfaceIntersectionSample? previous = null;
            Point2d? hint = null;
            foreach (var (t, point) in nodes)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!TryPlace(point, hint, out var current, out _))
                    return false;
                if (previousT is { } from && current.HasValue != previous.HasValue)
                {
                    var entering = current.HasValue;
                    if (!TryTrimTransition(read, from, t, entering, current ?? previous!.Value, out var boundary))
                        return false;
                    Add(boundary);
                    if (previous.HasValue)
                        Finish();
                }
                if (current is { } sample)
                {
                    hint = GetImplicitUv(sample);
                    Add(sample);
                }
                previous = current;
                previousT = t;
            }
            Finish();
            return true;

            void Add(SurfaceIntersectionSample sample)
            {
                if (run.Count == 0 || run[^1].Sample.Point.OffsetFrom(sample.Point).Length > _settings.Link * 1e-4)
                    run.Add(new(sample, 0, 0));
            }

            void Finish()
            {
                if (run.Count > 1)
                {
                    var arc = run.ToArray();
                    if (orient)
                        Orient(arc, arc[arc.Length / 2].Sample);
                    _arcs.Add(arc);
                }
                run.Clear();
            }
        }

        private bool TryTrimTransition(Func<double, FieldPoint> read, double low, double high, bool entering,
            SurfaceIntersectionSample inside, out SurfaceIntersectionSample boundary)
        {
            boundary = inside;
            var hint = GetImplicitUv(inside);
            for (var i = 0; i < 60; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var middle = double.Lerp(low, high, .5);
                if (!(middle > low && middle < high))
                    break;
                if (!TryPlace(read(middle), hint, out var sample, out var margin))
                    return false;
                var isInside = margin >= 0 && sample.HasValue;
                if (isInside)
                {
                    boundary = sample!.Value;
                    hint = GetImplicitUv(boundary);
                }
                if (isInside == entering)
                    high = middle;
                else
                    low = middle;
            }
            return true;
        }

        private Point2d[] ReadClipSites(SplineIntersectionBezierPiece cell)
        {
            var plane = equation.Analytic as PlanarSurface3d;
            if (plane is null && equation.Algebraic is null)
                return [];
            var domain = _implicit.Surface.ActiveSurfaceBounds;
            if (plane is not null && HasInteriorControlNet(cell.Surface, plane, domain))
                return [];

            var sites = new List<Point2d>();
            var cutTolerance = Math.Min(1e-10 * _settings.Size, tolerance / 32);
            var other = _implicit.Surface;
            foreach (var edge in new[]
            {
                other.CreateIsoCurveAtU(domain.Min.X), other.CreateIsoCurveAtU(domain.Max.X),
                other.CreateIsoCurveAtV(domain.Min.Y), other.CreateIsoCurveAtV(domain.Max.Y),
            })
            {
                cancellationToken.ThrowIfCancellationRequested();
                var found = cell.Surface.FindCurveContacts(edge, cutTolerance, null, null, includePoints: true, cancellationToken);
                foreach (var point in found.Points)
                    sites.Add(point.SurfaceParameters);
                foreach (var overlap in found.Overlaps)
                {
                    sites.Add(overlap.Trace.EvaluateUv(overlap.CurveParameters.Min));
                    sites.Add(overlap.Trace.EvaluateUv(overlap.CurveParameters.Max, SplineKnotSide.Left));
                }
            }
            return sites.ToArray();

            static bool HasInteriorControlNet(BSplineSurface surface, PlanarSurface3d plane, Bounds2d domain)
            {
                foreach (var control in surface.ControlPoints)
                    if (SurfaceProjector.ProjectPlaneDisplacement(plane, control.OffsetFrom(plane.Origin)) is not { } uv ||
                        DomainMargin(domain, uv) < 0)
                        return false;
                return true;
            }
        }

        private void AddClipStations(BSplineSurface cell, SplineImplicitSection section, Func<double, FieldPoint> read,
            List<(double T, FieldPoint Point)> nodes)
        {
            // The exact chart boundary intersections add cuts even when both sampled ends are outside a narrow window.
            var range = section.SweepInterval;
            var cuts = new List<double> { 0, 1 };
            foreach (var uv in _clipSites)
            {
                var parameter = section.SweepAxis == SurfaceParameterAxis.U ? uv.X : uv.Y;
                var fraction = (parameter - range.Min) / range.Length;
                if (fraction is > 0 and < 1)
                {
                    var point = cell.Evaluate(uv.X, uv.Y);
                    if (point.OffsetFrom(read(fraction).Point).Length <= tolerance / 8)
                        cuts.Add(fraction);
                }
            }
            if (cuts.Count == 2)
                return;
            cuts.Sort();
            var previous = 0d;
            foreach (var t in cuts)
            {
                if (t <= previous)
                    continue;
                var mid = double.Lerp(previous, t, .5);
                nodes.Add((mid, read(mid)));
                if (t < 1)
                    nodes.Add((t, read(t)));
                previous = t;
            }
            nodes.Sort(static (a, b) => a.T.CompareTo(b.T));
        }
    }
}
