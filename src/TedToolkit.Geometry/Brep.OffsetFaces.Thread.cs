// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-offset/src/offset/offset_geometry_creation/thread_separator.rs
// (thread_land_end_on_original_turn, terminal_meridian_end and thread_round_seam_end).

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryOffsetThread(bool[] stationary, double distance, double reach, CancellationToken token)
    {
        if (_faces.Length > 512 || _edges.Length > 1536 || _vertices.Length > 1024 ||
            _loops.Length > 1024 || Tolerance <= 0)
            return null;
        var flankIds = Enumerable.Range(0, _faces.Length).Where(i => _faces[i].ScrewSweepDefinition != null).ToArray();
        if (flankIds.Length != 2 || stationary[flankIds[0]] || stationary[flankIds[1]] ||
            _faces[flankIds[0]].ScrewSweepDefinition?.ScrewDefinition?.Definition is not { } screw ||
            screw.Pitch <= 0 || !Frame3d.TryCreateFromStep(screw.AxisOrigin, screw.AxisDirection,
                screw.Profile.ControlPoints[0].OffsetFrom(screw.AxisOrigin), out var frame))
            return null;
        var thread = new ThreadOffset(this, frame, screw.Pitch, distance, Math.Min(reach, Tolerance), token);
        return thread.ReadSupports(stationary) ? thread.Build() : null;
    }

    // Work in the profile meridian of the source screw. The pitch fixes the lifted angle at a
    // vertex, whereas the split between two pieces of a land fixes its meridian modulo one turn.
    private sealed class ThreadOffset(Brep body, Frame3d frame, double pitch, double distance,
        double tolerance, CancellationToken token)
    {
        private readonly double _rise = pitch / Math.Tau;
        private readonly BrepFace[] _faces = (BrepFace[])body._faces.Clone();
        private readonly Dictionary<int, Flank> _flanks = [];
        private readonly Dictionary<int, double> _lands = [];
        private readonly Dictionary<int, (SurfaceSplineForm Form, Frame3d Frame, bool Swap)> _charts = [];
        private readonly bool?[] _sides = body.ReadOutwardSides();
        private int _shoulder, _cap, _round = -1;
        private double _lower, _upper, _root, _crest, _major, _minor, _center;
        private int _remainingSpans = 65536;

        private readonly record struct Station(double Angle, double Radius, double Height);
        private Point3d World(Station p) =>
            frame.ToWorld(new Point3d(p.Radius * Math.Cos(p.Angle), p.Radius * Math.Sin(p.Angle), p.Height));

        private static NotSupportedException Unsupported() =>
            new("The displaced thread would change a turn, a seam, or the order of its supports.");

        public bool ReadSupports(bool[] stationary)
        {
            var planes = new List<int>();
            var baseRadius = 0d;
            var clearance = Math.Max(body.Tolerance, tolerance) * 16;
            if (!(tolerance >= 1e-9 && pitch > clearance && Math.Abs(distance) < pitch / 2))
                return false;
            for (var i = 0; i < _faces.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var face = _faces[i];
                if (face.Loops.Length is < 1 or > 2 || _sides[i] is not { } reversed)
                    return false;
                if (face.Plane is { } plane)
                {
                    if (!plane.AxisU.Cross(plane.AxisV).TryGetLengthAndDirection(out _, out var normal) ||
                        normal.Cross(frame.ZAxis).Length > 1e-10)
                        return false;
                    planes.Add(i);
                }
                else if (face.SurfaceLabel is CylinderFaceLabel cylinder)
                {
                    var center = frame.ToLocal(cylinder.Frame.Origin);
                    if (double.Hypot(center.X, center.Y) > tolerance ||
                        cylinder.Frame.ZAxis.Subtract(frame.ZAxis).Length > 1e-10 ||
                        face.Surface is not { DegreeU: <= 3, DegreeV: <= 3, ControlPoints.Length: <= 256 } ||
                        !face.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                        return false;
                    if (stationary[i])
                    {
                        if (baseRadius != 0 || reversed)
                            return false;
                        baseRadius = cylinder.Radius;
                    }
                    else
                        _lands.Add(i, cylinder.Radius + distance);
                }
                else if (!stationary[i] && face.ScrewSweepDefinition is { ScrewDefinition.Definition: { } screw } sweep)
                {
                    if (!reversed || screw.RadialLaw != null || screw.Pitch != pitch ||
                        screw.AxisOrigin.OffsetFrom(frame.Origin).Length > tolerance ||
                        screw.AxisDirection.Subtract(frame.ZAxis).Length > 1e-10 ||
                        sweep.ScrewDefinitionChart.Placement != Transform3d.Identity ||
                        screw.Profile is not { Degree: 1, ControlPoints.Length: 2 } ||
                        sweep.FormDeviationBound > pitch / 100)
                        return false;
                    var a = frame.ToLocal(screw.Profile.ControlPoints[0]);
                    var b = frame.ToLocal(screw.Profile.ControlPoints[1]);
                    if (Math.Max(Math.Abs(a.Y), Math.Abs(b.Y)) > tolerance || Math.Min(a.X, b.X) <= 0 ||
                        !(a.Z - b.Z > clearance && Math.Abs(a.X - b.X) > clearance))
                        return false;
                    var slope = (b.Z - a.Z) / (b.X - a.X);
                    if (Math.Abs(slope) is < .1 or > 2)
                        return false;
                    _flanks.Add(i, new(slope, a.Z - slope * a.X, _rise, distance, sweep.FormDeviationBound));
                }
                else if (!stationary[i] && !reversed && _round < 0 &&
                    face.SurfaceLabel is ExactRoundFaceLabel { Class: ExactRoundClass.Circle, Leader: null,
                        NetKind: ExactRoundNetKind.Revolution, First.Kind: BlendSupportKind.Cylinder,
                        Second.Kind: BlendSupportKind.Plane })
                    _round = i;
                else
                    return false;
            }

            if (planes.Count != 3 || _lands.Count < 2 || _flanks.Count != 2 ||
                _flanks.Values.Count(f => f.Slope > 0) != 1)
                return false;
            planes.Sort((a, b) => Level(a).CompareTo(Level(b)));
            _shoulder = planes[1];
            _cap = planes[2];
            _lower = Level(_shoulder);
            _upper = Level(_cap) + (stationary[_cap] ? 0 : distance);
            _root = _lands.Values.Min();
            _crest = _lands.Values.Max();
            if (!stationary[planes[0]] || !stationary[_shoulder] || _faces[_shoulder].Loops.Length != 2 ||
                !(_lower - Level(planes[0]) > clearance && _upper - _lower > pitch &&
                    _upper - _lower <= 128 * pitch && _crest - _root > clearance && _root > pitch &&
                    _root > 8 * Math.Abs(distance) && baseRadius - _crest > clearance))
                return false;
            foreach (var (id, radius) in _lands)
                if (Math.Abs(radius - (_sides[id] == true ? _root : _crest)) > tolerance)
                    return false;
            foreach (var id in _flanks.Keys)
            {
                var profile = _faces[id].ScrewSweepDefinition!.ScrewDefinition!.Definition.Profile;
                var r0 = frame.ToLocal(profile.ControlPoints[0]).X;
                var r1 = frame.ToLocal(profile.ControlPoints[1]).X;
                if (Math.Abs(Math.Min(r0, r1) + distance - _root) > tolerance ||
                    Math.Max(r0, r1) + distance < _crest - tolerance)
                    return false;
            }

            var first = _flanks.Values.Single(f => f.Slope > 0);
            var second = _flanks.Values.Single(f => f.Slope < 0);
            // At the root the two flanks bound a gap. At the crest they bound the
            // complementary interval on the adjacent turn. Neither land may disappear.
            if (!(first.Height(_root) - second.Height(_root) > clearance &&
                second.Height(_crest) + pitch - first.Height(_crest) > clearance))
                throw Unsupported();
            if (_round >= 0)
            {
                var round = (ExactRoundFaceLabel)_faces[_round].SurfaceLabel!;
                var center = frame.ToLocal(round.ClassificationCenter);
                _minor = round.Radius + distance;
                _major = _crest - _minor;
                _center = _upper - _minor;
                if (!(_major > _minor && _minor > clearance && _root - _major > clearance &&
                    _center - _lower > pitch) ||
                    Math.Abs(double.Hypot(center.X, center.Y) - _major) > tolerance ||
                    Math.Abs(center.Z + round.Radius - Level(_cap)) > tolerance ||
                    !ExactRoundBuilder.CertifyExactRoundForm(round, _faces[_round].NurbsForm))
                    return false;
            }
            if (!body.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
                !body.HasValidShellOrientation(allowCurvedProof: true, token))
                throw new ArgumentException("The source thread is not a valid outward solid.");
            if (!stationary[_cap])
            {
                var old = _faces[_cap];
                var plane = old.Plane!;
                _faces[_cap] = new BrepFace(new PlanarSurface3d(plane.Origin.Along(frame.ZAxis, distance),
                    plane.AxisU, plane.AxisV), old.ModeledDomain ?? old.Surface.ActiveSurfaceBounds,
                    old.Loops.ToArray(), old.FirstSideIsReversed, old.MassAttribute).WithTolerance(old.Tolerance);
            }
            return true;

            double Level(int i) => frame.ToLocal(_faces[i].Plane!.Origin).Z;
        }

        // A flank has z = intercept + slope*r + rise*angle. Its outward normal has
        // cylindrical components sign(slope) * (slope, rise/r, -1) / length.
        // Offset in that normal, then eliminate the old radius and the azimuth change.
        private sealed class Flank(double slope, double intercept, double rise, double offset, double bound)
        {
            public double Slope => slope;
            public double SourceError => bound;
            public double OriginalHeight(double r) => intercept + slope * r;
            public double Height(double radius) => Profile(radius).Z;

            public (double Z, double Derivative) Profile(double radius)
            {
                // The source radius differs by at most |offset|. In the admitted
                // annulus |offset| < root/8, this radial map is strictly increasing.
                var a = radius - Math.Abs(offset);
                var b = radius + Math.Abs(offset);
                var n = Math.Sqrt(1 + slope * slope);
                var r = radius;
                double v = 0, x = 0, y = 0;
                for (var i = 0; i < 52; i++)
                {
                    r = (a + b) * .5;
                    v = offset * Math.Sign(slope) / double.Hypot(n, rise / r);
                    x = r + slope * v;
                    y = rise / r * v;
                    var target = double.Hypot(x, y);
                    if (target == radius)
                        break;
                    if (target < radius)
                        a = r;
                    else
                        b = r;
                }
                var delta = Math.Atan2(y, x);
                return (OriginalHeight(r) - v - rise * delta, slope * Math.Cos(delta) + rise / r * Math.Sin(delta));
            }
        }

        private void BuildSupports()
        {
            foreach (var (id, radius) in _lands)
            {
                var old = _faces[id];
                var original = (CylinderFaceLabel)old.SurfaceLabel!;
                if (!Frame3d.TryCreateFromStep(frame.Origin, frame.ZAxis, original.Frame.XAxis, out var axis))
                    throw Unsupported();
                var label = new CylinderFaceLabel(axis, radius);
                var form = SurfaceSplineForm.Create(label, new(0, _lower, Math.Tau, _upper));
                var swap = _sides[id] == true;
                _charts[id] = (form, axis, swap);
                Replace(id, swap ? form.Spline.SwapUV() : form.Spline, label);
            }
            if (_round >= 0)
            {
                var old = (ExactRoundFaceLabel)_faces[_round].SurfaceLabel!;
                var origin = frame.Origin.Along(frame.ZAxis, _center);
                if (!Frame3d.TryCreateFromStep(origin, frame.ZAxis,
                    old.ClassificationCenter.OffsetFrom(frame.Origin), out var axis))
                    throw Unsupported();
                var chart = SurfaceSplineForm.Create(new TorusFaceLabel(axis, _major, _minor, 0),
                    new(0, 0, Math.Tau, Math.PI / 2));
                var center = origin.Along(axis.XAxis, _major);
                var cap = _faces[_cap];
                var contact = cap.Plane!.GetParameters(center.Along(frame.ZAxis, _minor));
                var land = _charts[_lands.First(pair => pair.Value == _crest).Key];
                var label = old with
                {
                    First = new(BlendSupportKind.Cylinder, land.Form.Spline,
                        land.Form.ToSplineParameters(new(0, _center)), -_minor),
                    Second = new(BlendSupportKind.Plane, cap.Surface, contact, -_minor),
                    Radius = _minor, ClassificationCenter = center,
                };
                if (land.Frame.XAxis.Subtract(axis.XAxis).Length > 1e-10 ||
                    !ExactRoundBuilder.CertifyExactRoundForm(label, chart.Spline))
                    throw Unsupported();
                _charts[_round] = (chart, axis, false);
                Replace(_round, chart.Spline, label);
            }
            foreach (var (id, flank) in _flanks)
                Replace(id, BuildFlank(flank), null);

            void Replace(int id, BSplineSurface form, IBrepFaceLabel? label)
            {
                var old = _faces[id];
                _faces[id] = new BrepFace(form, old.Loops.ToArray(), old.FirstSideIsReversed, old.MassAttribute,
                    surfaceLabel: label).WithTolerance(old.Tolerance);
            }
        }

        private BSplineSurface BuildFlank(Flank flank)
        {
            var first = flank.Slope > 0 ? _crest : _root;
            var last = flank.Slope > 0 ? _root : _crest;
            var from = (_lower - flank.Height(first)) / _rise;
            var to = (_upper - flank.Height(last)) / _rise;
            // Quintic Hermite interpolation of sine and cosine. The remainder per
            // coordinate is at most crest * step^6 / (64 * 6!) on the whole span.
            var limit = Math.Min(.4, Math.Pow(2048 * tolerance / _crest, 1d / 6));
            var count = (int)Math.Ceiling((to - from) / limit);
            if (count is < 1 or > 4096)
                throw Unsupported();
            var step = (to - from) / count;
            var sections = 1;
            Point2d[] profile;
            while (true)
            {
                profile = new Point2d[3 * sections + 1];
                var dr = (last - first) / sections;
                var good = true;
                for (var i = 0; i < sections; i++)
                {
                    var r0 = double.Lerp(first, last, (double)i / sections);
                    var r1 = double.Lerp(first, last, (double)(i + 1) / sections);
                    var (a, da) = flank.Profile(r0);
                    var (b, db) = flank.Profile(r1);
                    var c = a + da * dr / 3;
                    var d = b - db * dr / 3;
                    profile[3 * i] = new(r0, a);
                    profile[3 * i + 1] = new(r0 + dr / 3, c);
                    profile[3 * i + 2] = new(r1 - dr / 3, d);
                    profile[3 * i + 3] = new(r1, b);
                    for (var j = 1; j < 8; j++)
                    {
                        var s = j / 8d;
                        var value = Cubic(a, c, d, b, s);
                        good &= Math.Abs(value - flank.Height(double.Lerp(r0, r1, s))) <= tolerance / 16;
                    }
                }
                if (good)
                    break;
                if (sections >= 16)
                    throw Unsupported();
                sections *= 2;
            }

            if ((5 * count + 1) * profile.Length > 131072)
                throw Unsupported();
            var points = new Point3d[(5 * count + 1) * profile.Length];
            for (var i = 0; i <= count; i++)
            {
                token.ThrowIfCancellationRequested();
                var u = double.Lerp(from, to, (double)i / count);
                var (sin, cos) = Math.SinCos(u);
                for (var j = -2; j <= 2; j++)
                {
                    var index = 5 * i + j;
                    if (index < 0 || index > 5 * count)
                        continue;
                    var along = Math.Abs(j) == 2 ? 1 - step * step / 20 : 1;
                    var across = j * step / 5;
                    for (var k = 0; k < profile.Length; k++)
                    {
                        var r = profile[k].X;
                        points[index * profile.Length + k] = frame.ToWorld(new Point3d(
                            r * (along * cos - across * sin), r * (along * sin + across * cos),
                            profile[k].Y + _rise * (u + across)));
                    }
                }
            }
            return new(5, 3, points, Knots(5, count, from, to), Knots(3, sections, 0, 1));

            static double[] Knots(int degree, int n, double start, double end)
            {
                var result = new double[(n + 1) * degree + 2];
                result[0] = start;
                result[^1] = end;
                for (var i = 0; i <= n; i++)
                    Array.Fill(result, double.Lerp(start, end, (double)i / n), 1 + degree * i, degree);
                return result;
            }
        }

        private static double Cubic(double a, double b, double c, double d, double t)
        {
            var s = 1 - t;
            return s * (s * (s * a + 3 * t * b) + 3 * t * t * c) + t * t * t * d;
        }

        public Brep Build()
        {
            BuildSupports();
            var vertices = (BrepVertex[])body._vertices.Clone();
            var edges = (BrepEdge[])body._edges.Clone();
            var incidents = Enumerable.Range(0, vertices.Length).Select(_ => new HashSet<int>()).ToArray();
            var affected = new List<(int Index, BrepEdgeUseReference A, BrepEdgeUseReference B)>();
            for (var i = 0; i < edges.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                if (body.GetRadialEdgeUses(new(i)) is not [var a, var b] ||
                    edges[i].StartVertex is not { } start || edges[i].EndVertex is not { } end)
                    throw Unsupported();
                var left = a.Face.Index;
                var right = b.Face.Index;
                incidents[start.Index].Add(left);
                incidents[start.Index].Add(right);
                incidents[end.Index].Add(left);
                incidents[end.Index].Add(right);
                if (_flanks.ContainsKey(left) || _flanks.ContainsKey(right) ||
                    _charts.ContainsKey(left) || _charts.ContainsKey(right))
                    affected.Add((i, a, b));
            }

            var stations = new Station[vertices.Length];
            for (var i = 0; i < vertices.Length; i++)
            {
                var set = incidents[i];
                if (!set.Any(id => _flanks.ContainsKey(id) || _charts.ContainsKey(id)))
                    continue;
                var station = MoveVertex(vertices[i], set);
                stations[i] = station;
                vertices[i] = vertices[i] with { Point = World(station) };
            }

            var loops = (BrepLoop[])body._loops.Clone();
            var trims = new Dictionary<int, BrepTrim[]>();
            foreach (var (index, a, b) in affected)
            {
                token.ThrowIfCancellationRequested();
                var edge = edges[index];
                var start = edge.StartVertex!.Value.Index;
                var end = edge.EndVertex!.Value.Index;
                var at = Boundary(edge, a.Face.Index, b.Face.Index, stations[start], stations[end]);
                var (curve, left, right) = FitEdge(vertices[start].Point, vertices[end].Point, at, a, b);
                edges[index] = new BrepEdge(curve, new(0, 1), edge.StartVertex, edge.EndVertex)
                    { Tolerance = edge.Tolerance, MassAttribute = edge.MassAttribute };
                Replace(a, left);
                Replace(b, right);
            }
            foreach (var (id, loop) in trims)
                loops[id] = new(loop);
            return new(vertices, edges, loops, _faces, body._shells, body._regions, body.Tolerance);

            void Replace(BrepEdgeUseReference use, BSplineCurve2d curve)
            {
                var id = _faces[use.Face.Index].Loops[use.LoopIndex].Index;
                if (!trims.TryGetValue(id, out var loop))
                {
                    loop = new BrepTrim[loops[id].TrimCount];
                    for (var j = 0; j < loop.Length; j++)
                        loop[j] = loops[id].GetTrim(j);
                    trims.Add(id, loop);
                }
                loop[use.TrimIndex] = loop[use.TrimIndex] with { ParameterCurve = curve };
            }
        }

        private Station MoveVertex(BrepVertex vertex, HashSet<int> incident)
        {
            var p = frame.ToLocal(vertex.Point);
            var old = double.Hypot(p.X, p.Y);
            var angle = Math.Atan2(p.Y, p.X);
            var radius = double.NaN;
            var height = double.NaN;
            var epsilon = Math.Max(vertex.Tolerance, body.Tolerance);
            Flank? flank = null;
            foreach (var id in incident)
            {
                if (_lands.TryGetValue(id, out var r))
                {
                    if (Math.Abs(r - distance - old) > epsilon ||
                        double.IsFinite(radius) && Math.Abs(r - radius) > tolerance)
                        throw Unsupported();
                    radius = r;
                }
                else if (_flanks.TryGetValue(id, out var current))
                {
                    if (flank != null)
                        throw Unsupported();
                    flank = current;
                    var turns = Math.Round((p.Z - flank.OriginalHeight(old) - _rise * angle) / pitch);
                    angle += Math.Tau * turns;
                    if (Math.Abs(p.Z - flank.OriginalHeight(old) - _rise * angle) > flank.SourceError + epsilon)
                        throw Unsupported();
                }
                else if (id == _cap || id == _shoulder)
                {
                    if (double.IsFinite(height))
                        throw Unsupported();
                    height = id == _cap ? _upper : _lower;
                }
                else if (id != _round)
                    throw Unsupported();
            }

            if (incident.Contains(_round))
            {
                if (incident.Contains(_cap) && flank == null && !double.IsFinite(radius))
                {
                    var original = frame.ToLocal(body._faces[_cap].Plane!.Origin).Z;
                    if (Math.Abs(old - _major) > tolerance / 4 || Math.Abs(p.Z - original) > tolerance / 4)
                        throw Unsupported();
                    radius = _major;
                }
                else if (double.IsFinite(height))
                    throw Unsupported();
                else if (double.IsFinite(radius))
                    height = _center + Math.Sqrt(Math.Max(0, _minor * _minor - (radius - _major) * (radius - _major)));
                else if (flank is { Slope: > 0 })
                {
                    // The round seam stays in its source half-plane. On the descending
                    // flank its height difference increases strictly along the section.
                    var lo = 0d;
                    var hi = Math.Acos((_root - _major) / _minor);
                    if (!(Residual(lo) < 0 && Residual(hi) > 0))
                        throw Unsupported();
                    for (var k = 0; k < 52; k++)
                    {
                        var mid = (lo + hi) / 2;
                        if (Residual(mid) < 0)
                            lo = mid;
                        else
                            hi = mid;
                    }
                    radius = _major + _minor * Math.Cos(lo);
                    height = _center + _minor * Math.Sin(lo);

                    double Residual(double beta) => _center + _minor * Math.Sin(beta) -
                        flank.Height(_major + _minor * Math.Cos(beta)) - _rise * angle;
                }
                else
                    throw Unsupported();
            }
            if (flank != null && double.IsFinite(radius))
            {
                if (double.IsFinite(height))
                {
                    var target = (height - flank.Height(radius)) / _rise;
                    if (!(Math.Abs(target - angle) < Math.PI))
                        throw Unsupported();
                    angle = target;
                }
                else
                    height = flank.Height(radius) + _rise * angle;
            }
            // A meridian meets the same rail once on every turn. Keep the strict
            // half-pitch window of thread_edge_at_meridian, including the seam.
            if (!(radius > 0 && height >= _lower - tolerance && height <= _upper + tolerance &&
                Math.Abs(height - p.Z) < pitch / 2))
                throw Unsupported();
            return new(angle, radius, height);
        }

        private Func<double, Station> Boundary(BrepEdge source, int left, int right, Station a, Station b)
        {
            if (_flanks.TryGetValue(left, out var flank) || _flanks.TryGetValue(right, out flank))
            {
                var side = _flanks.ContainsKey(left) ? right : left;
                if (_lands.ContainsKey(side))
                {
                    if (!(Math.Abs(a.Radius - b.Radius) <= tolerance &&
                        Math.Abs(a.Angle - b.Angle) <= Math.Tau + tolerance))
                        throw Unsupported();
                    // Shared helical rail, lifted on the source turn.
                    return t => new(double.Lerp(a.Angle, b.Angle, t), a.Radius, double.Lerp(a.Height, b.Height, t));
                }
                if (side == _round)
                    return OnRound;
                if (side != _shoulder && side != _cap)
                    throw Unsupported();
                return t =>
                {
                    var r = double.Lerp(a.Radius, b.Radius, t);
                    return new((a.Height - flank.Height(r)) / _rise, r, a.Height);
                };
            }
            if (left == _round && right == _round)
            {
                // Positive rational weights preserve the half-plane and distance
                // bound of every Euclidean pole on the trimmed source meridian.
                var meridian = _charts[_round].Frame;
                if (BrepCurveGeometry.ReadExactAffineSpline(source.Curve, source.Interval)
                    is not { ControlPoints.Length: <= 128 } seam)
                    throw Unsupported();
                foreach (var pole in seam.ControlPoints)
                {
                    var local = meridian.ToLocal(pole);
                    if (!(local.X > 0 && Math.Abs(local.Y) <= tolerance / 8))
                        throw Unsupported();
                }
                return OnRound;
            }
            var sweep = Math.IEEERemainder(b.Angle - a.Angle, Math.Tau);
            if (_lands.ContainsKey(left) && _lands.ContainsKey(right))
            {
                if (left == right || source.Curve is not (LineSegment3d or Line3d) && source.IsNativeBareLine != true ||
                    Math.Abs(sweep) > 1e-8 || Math.Abs(a.Radius - b.Radius) > tolerance ||
                    Math.Abs(a.Height - b.Height) < tolerance)
                    throw Unsupported();
                var x = source.Curve.Evaluate(source.Interval.Min);
                var y = source.Curve.Evaluate(source.Interval.Max);
                if (y.OffsetFrom(x).Cross(frame.ZAxis).Length > tolerance / 8 ||
                    x.OffsetFrom(body._vertices[source.StartVertex!.Value.Index].Point).Cross(frame.ZAxis).Length > tolerance / 8)
                    throw Unsupported();
                return t => new(a.Angle, a.Radius, double.Lerp(a.Height, b.Height, t));
            }
            if (Math.Abs(a.Height - b.Height) > tolerance || Math.Abs(a.Radius - b.Radius) > tolerance)
                throw Unsupported();
            if (source.StartVertex == source.EndVertex)
            {
                if (!((left == _round && right == _cap) || (left == _cap && right == _round)))
                    throw Unsupported();
                var q = frame.ToLocal(source.Curve.Evaluate(source.Interval.Evaluate(.25)));
                sweep = Math.CopySign(Math.Tau, q.Y * Math.Cos(a.Angle) - q.X * Math.Sin(a.Angle));
            }
            return t => new(a.Angle + sweep * t, a.Radius, a.Height);

            Station OnRound(double t)
            {
                var beta = double.Lerp(Math.Atan2(a.Height - _center, a.Radius - _major),
                    Math.Atan2(b.Height - _center, b.Radius - _major), t);
                var radius = _major + _minor * Math.Cos(beta);
                var z = _center + _minor * Math.Sin(beta);
                return new(flank == null ? a.Angle : (z - flank.Height(radius)) / _rise, radius, z);
            }
        }

        private Point2d Parameters(BrepEdgeUseReference use, Station station, Point3d point, double t, Func<double, Station> at)
        {
            var id = use.Face.Index;
            var surface = _faces[id];
            Point2d uv;
            if (surface.Plane is { } plane)
                uv = plane.GetParameters(point);
            else if (_flanks.TryGetValue(id, out var flank))
            {
                var v = (station.Radius - _root) / (_crest - _root);
                uv = new(station.Angle, flank.Slope > 0 ? 1 - v : v);
            }
            else
            {
                var (form, axis, swap) = _charts[id];
                var local = axis.ToLocal(point);
                var angle = Math.Atan2(local.Y, local.X);
                if (Math.Abs(angle) < 1e-11)
                {
                    // Endpoint of a crossing: approach the seam from inside the edge.
                    // A generator lying on the seam instead retains its authored side.
                    var probe = axis.ToLocal(World(at(t < .5 ? .001 : .999)));
                    if (Math.Abs(probe.Y) > 1e-10 * station.Radius)
                        angle = probe.Y < 0 ? Math.Tau : 0;
                    else
                    {
                        var old = body._faces[id];
                        var trim = body._loops[old.Loops[use.LoopIndex].Index].GetTrim(use.TrimIndex).ParameterCurve;
                        var q = trim.Evaluate((trim.DomainStart + trim.DomainEnd) / 2);
                        var bounds = old.Surface.ActiveSurfaceBounds;
                        var upper = swap ? q.Y > bounds.V.Midpoint : q.X > bounds.U.Midpoint;
                        angle = upper ? Math.Tau : 0;
                    }
                }
                else if (angle < 0)
                    angle += Math.Tau;
                var height = id == _round ? Math.Clamp(Math.Atan2(station.Height - _center, station.Radius - _major),
                    0, Math.PI / 2) : station.Height;
                uv = form.ToSplineParameters(new(angle, height));
                if (angle == Math.Tau)
                    uv = new(form.ModeledDomain.Max.X, uv.Y);
                if (swap)
                    uv = new(uv.Y, uv.X);
            }
            var domain = surface.Surface.ActiveSurfaceBounds;
            if (!domain.Contains(uv, 1e-9))
                throw Unsupported();
            return domain.Clamp(uv);
        }

        // Fit the spatial edge and both pcurves on the same subdivision. Reject a
        // chart crossing rather than fitting through a jump between copies of a seam.
        private (BSplineCurve Curve, BSplineCurve2d Left, BSplineCurve2d Right) FitEdge(
            Point3d from, Point3d to, Func<double, Station> at, BrepEdgeUseReference left, BrepEdgeUseReference right)
        {
            var a = _faces[left.Face.Index].Surface;
            var b = _faces[right.Face.Index].Surface;
            var points = new List<Point3d>();
            var first = new List<Point2d>();
            var second = new List<Point2d>();
            var knots = new List<double> { 0, 0, 0, 0 };
            var start = Sample(0);
            var end = Sample(1);
            var budget = tolerance / 5;
            if (start.Point.OffsetFrom(from).Length > budget ||
                end.Point.OffsetFrom(to).Length > budget)
                throw Unsupported();
            if (left.Face.Index == _round && right.Face.Index == _round)
            {
                // A seam needs the actual isocurve. A cubic approximation can be
                // within the edge budget and still miss the periodic join.
                var begin = start.First.Y;
                var finish = end.First.Y;
                if (start.First.X == start.Second.X || begin == finish)
                    throw Unsupported();
                var span = new ParameterInterval(Math.Min(begin, finish), Math.Max(begin, finish));
                var seam = a.CreateIsoCurveAtU(start.First.X, span).Reparameterize(new(0, 1));
                return (begin < finish ? seam : seam.Reverse(),
                    new(1, [start.First, end.First], [0, 0, 1, 1]),
                    new(1, [start.Second, end.Second], [0, 0, 1, 1]));
            }
            Add(start);
            Fit(0, start, 1, end, 0);
            knots.Add(1);
            var values = knots.ToArray();
            return (new(3, points.ToArray(), values), new(3, first.ToArray(), values), new(3, second.ToArray(), values));

            EdgeSample Sample(double t)
            {
                var station = at(t);
                var point = World(station);
                return new(point, Parameters(left, station, point, t, at), Parameters(right, station, point, t, at));
            }

            void Add(EdgeSample p)
            {
                points.Add(p.Point);
                first.Add(p.First);
                second.Add(p.Second);
            }

            void Fit(double lo, EdgeSample p, double hi, EdgeSample q, int depth)
            {
                token.ThrowIfCancellationRequested();
                if (depth > 18 || points.Count > 12288 || --_remainingSpans < 0)
                    throw Unsupported();
                var r = Sample(double.Lerp(lo, hi, 1d / 3));
                var s = Sample(double.Lerp(lo, hi, 2d / 3));
                var c = Control(p, r, s, q);
                var d = Control(q, s, r, p);
                for (var i = 1; i < 8; i++)
                {
                    var t = i / 8d;
                    var point = new Point3d(
                        Cubic(p.Point.X, c.Point.X, d.Point.X, q.Point.X, t),
                        Cubic(p.Point.Y, c.Point.Y, d.Point.Y, q.Point.Y, t),
                        Cubic(p.Point.Z, c.Point.Z, d.Point.Z, q.Point.Z, t));
                    if (point.OffsetFrom(World(at(double.Lerp(lo, hi, t)))).Length <= budget &&
                        Lift(a, p.First, c.First, d.First, q.First, t).OffsetFrom(point).Length <= budget &&
                        Lift(b, p.Second, c.Second, d.Second, q.Second, t).OffsetFrom(point).Length <= budget)
                        continue;
                    var mid = (lo + hi) / 2;
                    var center = Sample(mid);
                    Fit(lo, p, mid, center, depth + 1);
                    Fit(mid, center, hi, q, depth + 1);
                    return;
                }
                Add(c);
                Add(d);
                Add(q);
                knots.Add(hi);
                knots.Add(hi);
                knots.Add(hi);
            }

            EdgeSample Control(EdgeSample p, EdgeSample r, EdgeSample s, EdgeSample q) => new(
                new(Pole(p.Point.X, r.Point.X, s.Point.X, q.Point.X),
                    Pole(p.Point.Y, r.Point.Y, s.Point.Y, q.Point.Y), Pole(p.Point.Z, r.Point.Z, s.Point.Z, q.Point.Z)),
                a.ActiveSurfaceBounds.Clamp(Uv(p.First, r.First, s.First, q.First)),
                b.ActiveSurfaceBounds.Clamp(Uv(p.Second, r.Second, s.Second, q.Second)));

            static Point2d Uv(Point2d p, Point2d r, Point2d s, Point2d q) =>
                new(Pole(p.X, r.X, s.X, q.X), Pole(p.Y, r.Y, s.Y, q.Y));
            static double Pole(double p, double r, double s, double q) =>
                p + 3 * (r - p) - 1.5 * (s - p) + (q - p) / 3;
            static Point3d Lift(BSplineSurface surface, Point2d p, Point2d r, Point2d s, Point2d q, double t)
            {
                var uv = surface.ActiveSurfaceBounds.Clamp(new(Cubic(p.X, r.X, s.X, q.X, t), Cubic(p.Y, r.Y, s.Y, q.Y, t)));
                return surface.Evaluate(uv.X, uv.Y);
            }
        }

        private readonly record struct EdgeSample(Point3d Point, Point2d First, Point2d Second);
    }
}
