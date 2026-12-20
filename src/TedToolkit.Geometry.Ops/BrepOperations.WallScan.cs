// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts wall_scan and its helpers in solidcore-ops/src/wall_scan.rs and Probe in probe.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Scans a mating face along its inward normal for wall thickness, openings and obstructions.</summary>
    /// <param name="record">The B-rep to probe, with lengths in mm.</param>
    /// <param name="query">Face IDs, plane, scan depths and samples in that plane.</param>
    /// <param name="cancellationToken">Cancels before scanning or between rays.</param>
    /// <returns>The scan, or null for invalid query numbers, limits, face IDs, collinear axes or a refused box or ray.</returns>
    /// <remarks>Each face is sampled on a 12 by 12 grid for back planes. Each line is sampled in 64 segments
    /// before changes are bisected. Features narrower than the sample spacing can be missed.</remarks>
    /// <exception cref="ArgumentNullException">The record or query is null.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static WallScan? ScanWall(BrepRecord record, WallQuery query, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(record);
        ArgumentNullException.ThrowIfNull(query);
        cancellationToken.ThrowIfCancellationRequested();
        if (query.Faces is not { Length: > 0 and <= 64 } || query.Points is not { Length: <= 4096 } ||
            query.Lines is not { Length: <= 256 } || query.Reach is not (> 0 and <= 2000) ||
            query.Front is not (>= 0 and <= 2000) || !query.Origin.IsFinite || !query.SectionAxis.IsFinite ||
            query.Faces.Any(face => (uint)face.Index >= record.Faces.Length) ||
            query.Points.Any(point => !point.IsFinite) || query.Lines.Any(line => !line.Start.IsFinite || !line.End.IsFinite) ||
            !FormCurveGeometry3d.TryGetSelectionNormal(query.X, query.Y, out var z))
            return null;

        var body = BrepConverter.ToKernel(record);
        try
        {
            return new WallScanner(body, query, z, cancellationToken).Scan();
        }
        catch (Exception error) when (WallScanner.IsRefusal(error))
        {
            return null;
        }
    }

    private sealed class WallScanner(Brep body, WallQuery query, Vector3d z, CancellationToken cancellationToken)
    {
        private const double FlatCurvature = 1e-6;
        private readonly PreparedBrepRayQueries _rays = body.PrepareRayQueries();
        private readonly bool?[] _outward = body.ReadOutwardSides();
        private readonly Dictionary<BrepFaceId, Vector3d> _planes = [];
        private readonly Dictionary<BrepFaceId, FaceUvRegion> _outlines = [];
        private readonly Dictionary<(BrepFaceId, BrepFaceId), bool> _hollows = [];
        private readonly List<Crossing> _backs = [];
        private bool _outline;
        private int _rayCount;
        private double Zone => body.Tolerance;

        private readonly record struct Crossing(BrepFaceHit Hit, Vector3d Normal, double Cosine)
        {
            internal bool Entering => Cosine < 0;
        }

        private readonly record struct Column(WallVerdict Verdict, bool Tube = false, double Exit = 0);

        internal static bool IsRefusal(Exception error) => error is ArgumentException or ArithmeticException or NotSupportedException;

        internal WallScan? Scan()
        {
            FindBacks();
            var nearest = NearestBack(query.Origin);
            var gridPlanes = _planes.ToArray();
            var points = new WallVerdict[query.Points.Length];
            var exits = new double[points.Length];
            var tube = false;
            for (var i = 0; i < points.Length; i++)
            {
                var sample = ReadColumn(query.Points[i]);
                tube |= sample.Tube;
                points[i] = sample.Verdict;
                exits[i] = sample.Exit;
            }
            var lines = new WallRun[query.Lines.Length][];
            for (var i = 0; i < lines.Length; i++)
            {
                // A window can open a hollow on only some lines through the same face pair.
                _planes.Clear();
                foreach (var pair in gridPlanes)
                    _planes.Add(pair.Key, pair.Value);
                _hollows.Clear();
                var (start, end) = query.Lines[i];
                if (!OnPlane(start).TryGetDistance(OnPlane(end), out var length))
                    return null;
                lines[i] = Runs(start, end, length.Value, ref tube);
            }
            return new(nearest?.Depth ?? 0, tube, nearest?.Cosine < .999_999_999, points, exits, lines, _rayCount);
        }

        private Point3d OnPlane(Point2d at) => query.Origin.Along(query.X, at.X).Along(query.Y, at.Y);

        private void FindBacks()
        {
            const int grid = 12;
            var level = query.Faces.All(face => body.GetFace(face).Plane is not null);
            var entered = false;
            foreach (var face in query.Faces)
            {
                // Each narrow flange toe needs its own grid, even when the gap spans many cells.
                var corners = body.GetFaceBounds(face, BrepBoundsMode.Tight, Zone).GetCorners();
                var xs = corners.Select(point => point.GetSignedProjection(query.Origin, query.X)).ToArray();
                var ys = corners.Select(point => point.GetSignedProjection(query.Origin, query.Y)).ToArray();
                var (x, y) = (xs.Min(), ys.Min());
                var (dx, dy) = (xs.Max() - x, ys.Max() - y);
                for (var i = 0; i < grid; i++)
                for (var j = 0; j < grid; j++)
                {
                    var on = OnPlane(new(x + dx * ((2 * i + 1) / (2d * grid)), y + dy * ((2 * j + 1) / (2d * grid))));
                    var hits = Crossings(on.Along(z, -query.Front));
                    if (hits.Count == 0 || !hits[0].Entering || !query.Faces.Contains(hits[0].Hit.Face))
                        continue;
                    entered = true;
                    level &= Math.Abs(hits[0].Hit.Distance - query.Front) <= Zone;
                    for (var k = 1; k < hits.Count; k++)
                    {
                        var hit = hits[k];
                        if (hit.Cosine >= WallScan.TaperCosine && hit.Hit.Distance - query.Front > Zone &&
                            !_backs.Exists(back => back.Hit.Face == hit.Hit.Face) && Flat(hit))
                            _backs.Add(hit);
                    }
                }
            }
            _outline = entered && level;
        }

        private (double Depth, double Cosine)? NearestBack(Point3d on)
        {
            (double Depth, double Cosine)? nearest = null;
            foreach (var back in _backs)
            {
                // Keep the plane equation's two dot products separate as in line_plane_intersect.
                var d = -back.Hit.Point.GetSignedProjection(default, back.Normal);
                var depth = -(d + on.GetSignedProjection(default, back.Normal)) / z.Dot(back.Normal);
                if (depth > Zone && (nearest is null || depth < nearest.Value.Depth))
                    nearest = (depth, back.Cosine);
            }
            return nearest;
        }

        private BrepFaceHit[] Cast(Point3d start, Vector3d direction)
        {
            cancellationToken.ThrowIfCancellationRequested();
            _rayCount++;
            return _rays.FindFaceHits(start, direction);
        }

        private List<Crossing> Crossings(Point3d start)
        {
            var crossings = new List<Crossing>();
            var count = 0;
            foreach (var hit in Cast(start, z))
            {
                // FindFaceHits already returns forward hits in distance order.
                if (hit.Distance > query.Front + query.Reach || ++count > 256)
                    break;
                if (Outward(hit) is not { } normal || !normal.TryGetLengthAndDirection(out var length, out var n) ||
                    !double.IsFinite(length) || length <= 1e-9 || !z.TryNormalizeDirection(out var unit))
                    continue;
                var cosine = n.Dot(unit);
                var inside = crossings.Count != 0 && crossings[^1].Entering;
                if ((cosine < -1e-9 && !inside) || (cosine > 1e-9 && (inside || crossings.Count == 0)))
                    crossings.Add(new(hit, normal, cosine));
            }
            return crossings;
        }

        private Vector3d? Outward(BrepFaceHit hit)
        {
            if (_planes.TryGetValue(hit.Face, out var cached))
                return cached;
            var face = body.GetFace(hit.Face);
            var tolerance = Zone + face.Tolerance;
            try
            {
                if (_outward[hit.Face.Index] is not { } reversed ||
                    !body.TryGetFaceNormalAtPoint(new(hit.Face, reversed), hit.Point,
                        double.IsFinite(tolerance) ? tolerance : Zone, out var normal))
                    return null;
                if (face.Plane is not null)
                    _planes.Add(hit.Face, normal.Direction);
                return normal.Direction;
            }
            catch (Exception error) when (IsRefusal(error))
            {
                return null;
            }
        }

        private (double Max, double Min)? Curvature(Crossing crossing)
        {
            var hit = crossing.Hit;
            try
            {
                if (body.GetFacePrincipalCurvatures(hit.Face, hit.Point) is not { } k)
                    return null;
                return _outward[hit.Face.Index] == body.GetFace(hit.Face).FirstSideIsReversed
                    ? (k.MaximumPrincipalCurvature, k.MinimumPrincipalCurvature)
                    : (-k.MinimumPrincipalCurvature, -k.MaximumPrincipalCurvature);
            }
            catch (Exception error) when (IsRefusal(error))
            {
                return null;
            }
        }

        private bool Flat(Crossing hit) => _planes.ContainsKey(hit.Hit.Face) ||
            Curvature(hit) is { } k && Math.Abs(k.Max) <= FlatCurvature && Math.Abs(k.Min) <= FlatCurvature;

        private WallVerdict? Bend(Crossing hit, double depth)
        {
            if (_planes.ContainsKey(hit.Hit.Face) || Curvature(hit) is not { } k)
                return null;
            if (k.Min < -FlatCurvature)
                return Math.Abs(depth) * -k.Min <= 1 + 1e-9 ? WallVerdict.RootRadius : null;
            return k.Max > FlatCurvature && Math.Abs(depth) * k.Max <= 1 + 1e-9 ? WallVerdict.CornerRadius : null;
        }

        private Column ReadColumn(Point2d at)
        {
            var on = OnPlane(at);
            var start = on.Along(z, -query.Front);
            var hits = Crossings(start);
            if (hits.Count == 0)
                return OpenOrOff(on, null);
            var first = hits[0];
            if (!first.Entering)
                return new(WallVerdict.Proud);
            var depth = first.Hit.Distance - query.Front;
            if (depth < -Zone)
                return new(Bend(first, depth) == WallVerdict.RootRadius ? WallVerdict.RootRadius : WallVerdict.Proud);
            if (depth > Zone)
                return Bend(first, depth) == WallVerdict.CornerRadius ? new(WallVerdict.CornerRadius) : OpenOrOff(on, depth);
            if (!query.Faces.Contains(first.Hit.Face) && !query.Faces.Any(LiesOnFace))
                return new(Bend(first, depth) ?? WallVerdict.Off);

            var behind = new Column(WallVerdict.Behind);
            if (hits.Count < 2 || hits[1].Cosine < WallScan.TaperCosine || !Flat(hits[1]) ||
                NearestBack(on) is not { } back || hits[1].Hit.Distance - query.Front > back.Depth + Zone)
                return behind;
            var exit = hits[1].Hit;
            var open = new Column(WallVerdict.Flat, false, exit.Distance - query.Front);
            if (hits.Count < 3)
                return open;
            var next = hits[2];
            var pair = (exit.Face, next.Hit.Face);
            if (!_hollows.TryGetValue(pair, out var enclosed))
            {
                enclosed = Enclosed(start.Along(z, Middle(exit.Distance, next.Hit.Distance)));
                _hollows.Add(pair, enclosed);
            }
            if (!enclosed)
                return open;
            if (hits.Count < 4 || next.Cosine > -WallScan.TaperCosine || hits[3].Cosine < WallScan.TaperCosine ||
                !Flat(next) || !Flat(hits[3]))
                return behind;
            return new(WallVerdict.Flat, true, hits[3].Hit.Distance - query.Front);

            bool LiesOnFace(BrepFaceId face)
            {
                try
                {
                    return body.TryGetFaceParametersAtPoint(face, on, Zone, out _);
                }
                catch (Exception error) when (IsRefusal(error))
                {
                    return false;
                }
            }
        }

        private Column OpenOrOff(Point3d on, double? entry)
        {
            if (_outline && WithinOutlines(on) is { } inside)
                return new(inside ? WallVerdict.Open : WallVerdict.Off);
            var wall = NearestBack(on) is { } back ? back.Depth / 2 : 10 * Zone;
            var behind = on.Along(z, entry.HasValue ? Math.Min(wall, entry.Value / 2) : wall);
            foreach (var direction in (ReadOnlySpan<Vector3d>)[query.X, query.X.Scale(-1), query.Y, query.Y.Scale(-1)])
                if (!Cast(behind, direction).Any(hit => hit.Distance > 0))
                    return new(WallVerdict.Off);
            return new(WallVerdict.Open);
        }

        private bool? WithinOutlines(Point3d on)
        {
            bool? result = false;
            foreach (var id in query.Faces)
            {
                try
                {
                    var face = body.GetFace(id);
                    if (!face.Plane!.TryDropPoint(on, out var drop, face.Surface.ActiveSurfaceBounds) || drop.Distance > Zone)
                        continue;
                    if (!_outlines.TryGetValue(id, out var outline))
                    {
                        // Only the outer loop decides whether a miss is over a hole.
                        outline = face.Loops.Length <= 1 ? _rays.ReadRegion(id) :
                            new FaceUvRegion(body, face.WithLoops([face.Loops[0]]),
                                trimRecoveryTolerance: Math.Max(Zone, face.Tolerance));
                        _outlines.Add(id, outline);
                    }
                    if (outline.Contains(drop.Parameters, Zone, drop.Point))
                        return true;
                }
                catch (Exception error) when (IsRefusal(error))
                {
                    result = null;
                }
            }
            return result;
        }

        private bool Enclosed(Point3d at)
        {
            if (!FormCurveGeometry3d.TryGetSelectionNormal(query.SectionAxis, z, out var w))
                return false;
            try
            {
                foreach (var (s, t) in (ReadOnlySpan<(int, int)>)[(0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)])
                    if (!Cast(at, z.Scale(s).Add(w.Scale(t))).Any(hit => hit.Distance > 0))
                        return false;
                return true;
            }
            catch (Exception error) when (IsRefusal(error))
            {
                return false;
            }
        }

        private static double Middle(double a, double b) => a + (b - a) / 2;

        private WallRun[] Runs(Point2d a, Point2d b, double length, ref bool tube)
        {
            var bracket = Math.Max(WallScan.LineTolerance, Zone);
            var first = ReadColumn(a);
            tube |= first.Tube;
            var now = first.Verdict;
            var from = 0d;
            var runs = new List<WallRun> { new(0, now) };
            for (var i = 1; i <= 64; i++)
            {
                var to = i / 64d;
                var sample = ReadColumn(At(to));
                tube |= sample.Tube;
                for (var j = 0; j < 8 && now != sample.Verdict; j++)
                {
                    var (lo, hi, after) = (from, to, sample.Verdict);
                    for (var step = 0; step < 64 && (hi - lo) * length > bracket; step++)
                    {
                        var mid = Middle(lo, hi);
                        var verdict = ReadColumn(At(mid)).Verdict;
                        if (verdict == now)
                            lo = mid;
                        else
                            (hi, after) = (mid, verdict);
                    }
                    if ((hi - runs[^1].From) * length <= 10 * Zone)
                        runs[^1] = runs[^1] with { Verdict = after };
                    else
                        runs.Add(new(hi, after));
                    if (runs.Count >= 2 && runs[^2].Verdict == after)
                        runs.RemoveAt(runs.Count - 1);
                    (from, now) = (hi, after);
                }
                (from, now) = (to, sample.Verdict);
            }
            return runs.ToArray();

            Point2d At(double t) => new(a.X + (b.X - a.X) * t, a.Y + (b.Y - a.Y) * t);
        }
    }
}
