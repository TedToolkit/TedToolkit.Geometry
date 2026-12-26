// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/iso.rs::FaceTrims::ranges and doc/src/project.rs::helix_on_face.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryPickHelixGenerator(BrepFaceId face, BrepFace entity, Point3d point, ISurface3d surface, Frame3d frame,
        Bounds2d domain, bool angularV, out double angle)
    {
        angle = default;
        if (!point.IsFinite)
            return false;

        var box = Bounds3d.Empty;
        foreach (var vertex in Vertices)
            box = box.Include(vertex.Point);
        var size = box.Size.Length;
        if (!(size > 0 && double.IsFinite(size)))
            size = 1;
        size = Math.Max(size, 1e-9);
        if (ClosestPointOnFace(face, point) is not { } witness || witness.Distance > .25 * size)
            return false;

        // A pick over a hole still selects its original bearing. The nearest edge is only
        // a proximity witness. Drop the perpendicular foot on the untrimmed spline chart.
        var local = frame.ToLocal(point);
        var target = local.X == 0 && local.Y == 0 ? point :
            (ReadAnalyticFoot(surface, frame, point, 0)?.Position ?? point);
        if (!entity.NurbsForm.TryDropPoint(target, out var drop, domain, SurfacePointDropMode.OnSurface,
                size * 1e-3 + 1e-6, domain.Midpoint))
            return false;
        angle = angularV ? drop.Parameters.Y : drop.Parameters.X;
        return true;
    }

    private bool TryClipHelixGenerator(BrepFace face, bool angularV, double angle, ParameterInterval domain,
        out ParameterInterval extent)
    {
        extent = default;
        if (face.Loops.IsEmpty)
        {
            extent = domain;
            return true;
        }

        var cuts = new List<double>();
        var low = double.PositiveInfinity;
        var high = double.NegativeInfinity;
        foreach (var loopId in face.Loops)
        {
            var loop = GetLoop(loopId);
            Point3d? first = null;
            Point3d? previous = null;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                var uv = trim.ParameterCurve;
                if (BrepCurveGeometry.ReadExactAffineSpline(uv, new(uv.DomainStart, uv.DomainEnd)) is not { } spline)
                    return false;
                if (trim.IsReversed)
                    spline = spline.Reverse();
                foreach (var span in spline.GetBezierSpans())
                {
                    // Between knots and coordinate turns a rational span has at most
                    // one transverse crossing and any boundary run has ordered ends.
                    var turns = BSplineCurve.CoordinateStationaryParameters(span, new(1, 0, 0));
                    turns.UnionWith(BSplineCurve.CoordinateStationaryParameters(span, new(0, 1, 0)));
                    var a = span.DomainStart;
                    var p = span.Evaluate(a);
                    first ??= p;
                    if (previous is { } tail && tail != p)
                        Visit(null, 0, tail, 1, p);
                    foreach (var fraction in turns)
                    {
                        var b = double.Lerp(span.DomainStart, span.DomainEnd, fraction);
                        if (b <= a)
                            continue;
                        var q = span.Evaluate(b);
                        Visit(span, a, p, b, q);
                        (a, p) = (b, q);
                    }
                    previous = p;
                }
            }
            // A pole may leave a gap in the chart between two coincident 3D vertices.
            if (previous is { } end && first is { } start && end != start)
                Visit(null, 0, end, 1, start);
        }

        if (cuts.Count % 2 != 0)
            return false;
        cuts.Sort();
        for (var i = 0; i < cuts.Count; i += 2)
            Include(cuts[i], cuts[i + 1]);

        // cad-geom/src/helix.rs::axial_extent uses every retained piece, so merging adjacent ranges cannot
        // change these outer stations. A lone tangent contributes no height.
        if (!(low < high))
            return false;
        extent = new(low, high);
        return true;

        double Held(Point3d p) => angularV ? p.Y : p.X;
        double Along(Point3d p) => angularV ? p.X : p.Y;

        void Include(double min, double max)
        {
            min = Math.Max(min, domain.Min);
            max = Math.Min(max, domain.Max);
            if (min < max)
            {
                low = Math.Min(low, min);
                high = Math.Max(high, max);
            }
        }

        void Visit(BSplineCurve? curve, double a, Point3d p, double b, Point3d q)
        {
            // Half-open crossing parity counts a shared vertex once and a touch twice or zero times.
            if ((Held(p) > angle) == (Held(q) > angle))
            {
                if (Held(p) != angle || Held(q) != angle)
                    return;
                if (curve is not null)
                    foreach (var control in curve.ControlPoints)
                        if (Held(control) != angle)
                            return;
                Include(Math.Min(Along(p), Along(q)), Math.Max(Along(p), Along(q)));
                return;
            }
            if (Held(p) == angle || Held(q) == angle)
            {
                cuts.Add(Held(p) == angle ? Along(p) : Along(q));
                return;
            }
            if (curve is null)
            {
                cuts.Add(double.Lerp(Along(p), Along(q), (angle - Held(p)) / (Held(q) - Held(p))));
                return;
            }

            for (var step = 0; step < 80; step++)
            {
                var mid = .5 * a + .5 * b;
                if (mid == a || mid == b)
                    break;
                var point = curve.Evaluate(mid);
                if (Held(point) == angle)
                {
                    cuts.Add(Along(point));
                    return;
                }
                if ((Held(point) > angle) == (Held(p) > angle))
                    a = mid;
                else
                    b = mid;
            }
            cuts.Add(Along(curve.Evaluate(.5 * a + .5 * b)));
        }
    }
}
