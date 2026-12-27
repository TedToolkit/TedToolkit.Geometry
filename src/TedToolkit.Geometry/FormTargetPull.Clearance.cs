// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_clearance.rs, form_clearance/{target,separate}.rs.
// Complete rectangular charts and supported rounds. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The whole-surface result of a signed offset check.</summary>
public enum FormClearanceAnswer
{
    /// <summary>The requested separation or material side could not be certified.</summary>
    Unproven,
    /// <summary>Every point of the requested limit surface keeps the offset within tolerance.</summary>
    Kept,
    /// <summary>A limit-surface witness or the classified side of a separated component violates the request.</summary>
    Broken,
}

/// <summary>Why the clearance checker could not decide.</summary>
public enum FormClearanceReason
{
    /// <summary>The work budget or the smallest useful subdivision cell was reached.</summary>
    WorkLimit,
    /// <summary>A face cannot be represented by the supported pieces and their measurement charts.</summary>
    TargetSurface,
    /// <summary>The target's tolerances allow a gap too wide for this offset.</summary>
    TargetTolerance,
    /// <summary>A separated component could not be assigned to a material region.</summary>
    Side,
    /// <summary>A sheet has no material side for the requested signed clearance.</summary>
    Sheet,
}

/// <summary>A witness measured on the original limit surface, in model coordinates.</summary>
/// <param name="Distance">Distance to the target boundary, negative inside material.</param>
/// <param name="Point">The evaluation station on the surface.</param>
public readonly record struct FormClearanceWitness(double Distance, Point3d Point);

/// <summary>Result of one Form clearance request.</summary>
/// <param name="Answer">The whole-surface verdict for the requested subset.</param>
/// <param name="Reason">The reason when the answer is unproven.</param>
/// <param name="Least">The least favorable measured station, if available. Other stations can be lower.</param>
/// <param name="Cells">Cells compared with the target during the two proof walks.</param>
public readonly record struct FormPullClearance(FormClearanceAnswer Answer, FormClearanceReason? Reason,
    FormClearanceWitness? Least, int Cells);

public static partial class FormTargetPull
{
    /// <summary>Initial number of cell and point examinations shared by one edit.</summary>
    public const int MaximumClearanceLooks = 1 << 20;

    /// <summary>Certifies a signed offset over complete Catmull–Clark limit faces.</summary>
    /// <param name="body">The solid or sheet measured against every target face.</param>
    /// <param name="cage">The authored quad cage in the body's model coordinates.</param>
    /// <param name="faces">Cage face indices. Duplicates are collapsed and faces are processed in index order.</param>
    /// <param name="offset">Distance to keep outside material, or a negative distance to stay inside.</param>
    /// <param name="tolerance">Finite positive permitted shortfall, in model units.</param>
    /// <param name="remainingLooks">Shared work counter, initially <see cref="MaximumClearanceLooks"/>.
    /// Each answer spends at most the smaller half of the remaining looks.</param>
    /// <param name="creases">Authored sharpness of distinct cage edges.</param>
    /// <param name="cornerSharpness">Optional sharpness for each cage vertex.</param>
    /// <param name="controlError">Nonnegative error per coordinate of each supplied control.</param>
    /// <param name="cancellationToken">Cancels the proof, including the reconstruction of the measured witnesses.</param>
    /// <returns>The verdict for the whole selection and the least favorable measured point, when available.</returns>
    /// <remarks>Supports complete affine and positive-weight rectangular spline charts, and full spherical, ring toroidal,
    /// cylindrical and positive-radius frustum charts with the canonical rational net and analytic
    /// label. Planar disks and declared planes with one closed straight-edged outline can also
    /// use their trim support bounds.
    /// Other supports and trims return <see cref="FormClearanceReason.TargetSurface"/>. A whole-cell
    /// separation bound and a material-side decision are both required on solids.</remarks>
    /// <exception cref="ArgumentException">A distance, face index, crease, cage or target is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static FormPullClearance CheckClearance(Brep body, FormControlCage3d cage, ReadOnlySpan<int> faces,
        double offset, double tolerance, ref int remainingLooks, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, double controlError = 0, CancellationToken cancellationToken = default)
    {
        var ready = PrepareClearance(body, cage, faces, offset, tolerance, remainingLooks, creases,
            cornerSharpness, controlError, cancellationToken, out var reason);
        if (ready is not { } prepared)
            return new(FormClearanceAnswer.Unproven, reason, null, 0);
        var (work, surface) = prepared;
        try
        {
            return work.Check(surface, faces.ToArray().Distinct().Order().ToArray());
        }
        finally
        {
            remainingLooks = work.Left;
        }
    }

    private static (ClearanceWalk Walk, FormLimitCage Surface)? PrepareClearance(Brep body, FormControlCage3d cage,
        ReadOnlySpan<int> faces, double offset, double tolerance, int remainingLooks, ReadOnlySpan<SubdivisionCrease> creases,
        ReadOnlySpan<double> cornerSharpness, double controlError, CancellationToken cancellationToken,
        out FormClearanceReason? reason)
    {
        reason = null;
        ArgumentNullException.ThrowIfNull(body);
        ArgumentNullException.ThrowIfNull(cage);
        if (!double.IsFinite(offset))
            throw new ArgumentOutOfRangeException(nameof(offset));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(controlError >= 0 && double.IsFinite(controlError)))
            throw new ArgumentOutOfRangeException(nameof(controlError));
        ArgumentOutOfRangeException.ThrowIfNegative(remainingLooks);
        foreach (var face in faces)
            if ((uint)face >= cage.Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));
        foreach (var crease in creases)
            if (!(crease.Sharpness is >= 0 and <= 10))
                throw new ArgumentException("Crease sharpness must be from zero through ten.", nameof(creases));
        foreach (var corner in cornerSharpness)
            if (!(corner is >= 0 and <= 10))
                throw new ArgumentException("Corner sharpness must be from zero through ten.", nameof(cornerSharpness));
        if (!cornerSharpness.IsEmpty && cornerSharpness.Length != cage.Controls.Length)
            throw new ArgumentException("Provide one sharpness per control.", nameof(cornerSharpness));
        cancellationToken.ThrowIfCancellationRequested();
        if (body.Faces.IsEmpty)
            throw new ArgumentException("A clearance target needs boundary faces.", nameof(body));

        var positions = cage.Controls.ToArray();
        var bounds = Box(positions);
        foreach (var vertex in body.Vertices)
            bounds = bounds.Include(vertex.Point);
        var origin = bounds.Min.OffsetFrom(default).Add(bounds.Max.OffsetFrom(default)).Scale(.5).AsPoint();
        if (!origin.IsFinite)
            throw new ArgumentException("The body and cage need a finite common origin.");
        if (!ClearanceTarget.TryRead(body, origin, cancellationToken, out var target))
        {
            reason = FormClearanceReason.TargetSurface;
            return null;
        }
        var gap = Math.Abs(offset);
        var shift = 0d;
        var floor = gap - tolerance;
        var margin = 2 * target.Zone * (1 + 1e-9);
        if (!(floor > margin))
        {
            if (!target.Solid)
            {
                reason = FormClearanceReason.Sheet;
                return null;
            }
            shift = tolerance * (1 - 1d / 1024);
            floor = Math.Max(gap - (tolerance - shift), margin);
            if (floor >= gap + .75 * shift)
            {
                reason = FormClearanceReason.TargetTolerance;
                return null;
            }
        }
        else if (!target.Solid && offset < 0)
        {
            reason = FormClearanceReason.Sheet;
            return null;
        }

        var far = Math.Max(FormLimitCage.Largest(positions), origin.MaximumMagnitude);
        for (var i = 0; i < positions.Length; i++)
            positions[i] = positions[i].OffsetFrom(origin).AsPoint();
        var error = controlError + CertifiedGeometry.Gamma(4) * 2 * far;
        var surface = new FormLimitCage(cage, positions, error, creases.ToArray(), cornerSharpness.ToArray());
        var request = new ClearanceGoal(offset < 0 ? -1 : 1, floor, gap + shift, shift, gap - tolerance, tolerance);
        return (new ClearanceWalk(target, request, remainingLooks, cancellationToken), surface);
    }

    // Target::look and Work::shadow both use the evaluator's VecExt::normalized
    // (solidcore-nurbs/src/plan/vec.rs). At contact a tiny in-plane foot residual
    // has no direction. Use the outward normal there, and stop on a cancelled sum.
    // This affects only the shadow proposal, never the bounds or measured witness.
    private static bool TryClearanceDirection(Vector3d vector, out Vector3d unit)
    {
        var length = Math.Sqrt(vector.LengthSquared);
        unit = default;
        if (!(length > 1e-9 && double.IsFinite(length)))
            return false;
        unit = vector.Divide(length);
        return true;
    }

    private static Bounds3d Box(Point3d[] points)
    {
        var box = Bounds3d.Empty;
        foreach (var p in points)
            box = box.Include(p);
        return box;
    }

    private readonly record struct ClearanceGoal(int Side, double Floor, double Aim, double Shift, double Least, double Tolerance);
    private readonly record struct ClearanceView(double Distance, Vector3d Away);
    private readonly record struct ClearanceNear(int Face, Vector3d Hint, int Patch = 0, ClearancePatch? Leaf = null);
    private sealed record ClearanceLow(double Value, FormLimitCage.FormLimitCell Cell);
    private sealed record ClearanceOpen(FormLimitCage.FormLimitCell Cell, ClearanceNear[] Near);

    private sealed partial class ClearanceWalk(ClearanceTarget target, ClearanceGoal goal, int looks, CancellationToken token)
    {
        private const int Measured = 16;
        private int _spared = looks - looks / 2;
        internal int Left { get; private set; } = looks;

        private bool Look()
        {
            if ((Left & 31) == 0)
                token.ThrowIfCancellationRequested();
            if (Left <= _spared)
                return false;
            Left--;
            return true;
        }

        internal FormPullClearance Check(FormLimitCage surface, int[] faces)
        {
            var proved = Shadow(surface, faces);
            FormClearanceWitness? least = null;
            var cells = 0;
            var doubt = 1.75 * surface.Error * (1 + CertifiedGeometry.Gamma(4));
            for (var pass = 0; pass < 2; pass++)
            {
                var coarse = pass == 0;
                var before = Left;
                var (clear, lowest) = Examine(proved, faces, coarse, null, out _);
                cells += before - Left;

                // A sample can disprove the claim, never certify a whole hull.
                // Replay the lowest stations on the unshifted cage in source-ID order.
                var saved = _spared;
                if (coarse)
                {
                    var available = Left - saved;
                    _spared += available - available / 2;
                }
                Lower(lowest);
                _spared = saved;
                foreach (var low in lowest)
                {
                    var p = surface.OriginalCenter(low.Cell, token);
                    if (target.Measured(p, goal.Side) is { } distance &&
                        (least is null || goal.Side * distance < goal.Side * least.Value.Distance))
                        least = new(distance, target.World(p));
                }

                if (least is { } at && goal.Side * at.Distance < goal.Least - doubt)
                    return new(FormClearanceAnswer.Broken, null, least, cells);
                if (clear)
                    return VerifySide(proved, faces, least, cells);
            }
            return new(FormClearanceAnswer.Unproven, FormClearanceReason.WorkLimit, least, cells);
        }

        private FormLimitCage Shadow(FormLimitCage surface, int[] faces)
        {
            if (goal.Shift == 0)
                return surface;
            var moved = surface.Points.ToArray();
            foreach (var i in surface.RingPoints(faces))
            {
                var from = moved[i];
                Vector3d sum = default, by = default;
                for (var pass = 0; pass < 4 && Look(); pass++)
                {
                    if (target.Seen(from.Along(by, 1), .02 * goal.Tolerance) is not { } seen)
                        break;
                    sum = sum.Add(seen.Away.Scale(goal.Side));
                    if (!TryClearanceDirection(sum, out var unit))
                        break;
                    by = unit.Scale(goal.Shift * (1 - CertifiedGeometry.Gamma(16)));
                }
                moved[i] = from.Along(by, 1);
            }
            return surface.Moved(moved);
        }

        private (bool Clear, List<ClearanceLow> Lowest) Examine(FormLimitCage proved, int[] faces,
            bool coarse, List<RaiseStation>? stations, out bool blind)
        {
            blind = false;
            var fine = .125 * goal.Tolerance;
            var saved = _spared;
            if (coarse)
                _spared += (Left - saved) / 2;
            var clear = true;
            var lowest = new List<ClearanceLow>();
            var waiting = new LinkedList<ClearanceOpen>();
            var largest = 0d;
            foreach (var face in faces)
            {
                token.ThrowIfCancellationRequested();
                var cell = proved.Cell(face);
                largest = Math.Max(largest, Box(cell.Controls).Size.Length);
                waiting.AddLast(new ClearanceOpen(cell, target.All));
            }

            var worst = double.PositiveInfinity;
            while (waiting.First is not null)
            {
                var next = waiting.Count > (1 << 14) ? waiting.Last! : waiting.First!;
                waiting.Remove(next);
                if (!Look())
                {
                    clear = false;
                    break;
                }
                var (cell, near) = next.Value;
                var size = Box(cell.Controls).Size.Length;
                var remaining = target.NotClear(cell, near, goal.Floor, Math.Min(fine, .05 * size));
                if (remaining.Length == 0 && cell.Cuts.Length > 0)
                    continue;
                var center = cell.Center();
                if (target.Seen(center, fine) is not { } seen)
                {
                    blind = true;
                    clear = false;
                    break;
                }
                var value = goal.Side * seen.Distance;
                if (!coarse && value < goal.Floor)
                    value = target.Measured(center, goal.Side) is { } exact ? goal.Side * exact : goal.Aim;
                worst = Math.Min(worst, value);
                Keep(lowest, new(value, cell));
                if (stations is not null && value < goal.Aim - .1 * goal.Tolerance)
                    stations.Add(new(value, cell, seen.Away.Scale(goal.Side)));
                if (value < goal.Floor)
                {
                    clear = false;
                    if (!coarse)
                        break;
                }
                if (remaining.Length == 0)
                    continue;
                var missing = goal.Aim - worst;
                if ((coarse && worst < goal.Floor && cell.Bend() < .25 * missing &&
                    size < Math.Max(4 * missing, largest / 6)) || size < .25 * goal.Tolerance)
                {
                    clear = false;
                    continue;
                }
                foreach (var child in cell.Split(.1 * goal.Tolerance))
                    waiting.AddLast(new ClearanceOpen(child, remaining));
            }
            _spared = saved;
            return (clear, lowest);
        }

        private void Lower(List<ClearanceLow> lowest)
        {
            var fine = .1 * goal.Tolerance;
            var current = new List<ClearanceLow>(lowest);
            var still = 0;
            for (var round = 0; round < 24; round++)
            {
                var before = Best(lowest);
                var next = new List<ClearanceLow>();
                foreach (var low in current)
                    foreach (var child in low.Cell.Split(fine))
                    {
                        if (!Look())
                            return;
                        if (target.Seen(child.Center(), fine) is { } seen)
                            Keep(next, new(goal.Side * seen.Distance, child));
                    }
                foreach (var item in next)
                    Keep(lowest, item);
                current = next;
                still = Best(lowest) < before - fine ? 0 : still + 1;
                if (still == 3)
                    break;
            }

            static double Best(List<ClearanceLow> list) => list.Count == 0 ? double.PositiveInfinity : list[0].Value;
        }

        private static void Keep(List<ClearanceLow> lowest, ClearanceLow entry)
        {
            if (lowest.Count == Measured && lowest[^1].Value <= entry.Value)
                return;
            var i = 0;
            while (i < lowest.Count && lowest[i].Value <= entry.Value)
                i++;
            lowest.Insert(i, entry);
            if (lowest.Count > Measured)
                lowest.RemoveAt(Measured);
        }

        private FormPullClearance VerifySide(FormLimitCage proved, int[] faces, FormClearanceWitness? least, int cells)
        {
            if (target.Solid)
                foreach (var first in proved.Components(faces))
                {
                    var inside = target.Inside(proved.Cell(first).Center());
                    if (!inside.HasValue)
                        return new(FormClearanceAnswer.Unproven, FormClearanceReason.Side, least, cells);
                    if (inside.Value != (goal.Side < 0))
                        return new(FormClearanceAnswer.Broken, null, least, cells);
                }
            return new(FormClearanceAnswer.Kept, null, least, cells);
        }
    }

    private sealed class ClearanceTarget(Brep body, Point3d origin, bool solid, double zone, ClearancePiece[] pieces,
        double size, ClearanceBudget budget, CancellationToken token)
    {
        internal double Zone => zone;
        internal bool Solid => solid;
        internal ClearanceNear[] All { get; } = pieces.SelectMany(p =>
            Enumerable.Range(0, p.Round?.Patches.Length ?? p.Spans?.Length ?? 1)
                .Select(i => new ClearanceNear(p.Face.Index, default, i, p.Spans?[i]))).ToArray();
        internal Point3d World(Point3d p) => origin.Along(p.OffsetFrom(default), 1);

        internal static bool TryRead(Brep target, Point3d origin, CancellationToken token, out ClearanceTarget result)
        {
            result = null!;
            var outward = target.ReadOutwardSides();
            var solid = target.GetMaterialCensus().SolidCount != 0;
            var pieces = new ClearancePiece[target.Faces.Length];
            var zone = target.Tolerance;
            foreach (var edge in target.Edges)
                zone = Math.Max(zone, edge.Tolerance);
            foreach (var vertex in target.Vertices)
                zone = Math.Max(zone, vertex.Tolerance);
            var size = 0d;
            var budget = new ClearanceBudget();
            for (var i = 0; i < pieces.Length; i++)
            {
                token.ThrowIfCancellationRequested();
                var face = target.Faces[i];
                var support = face.Surface;
                if (face.Loops.Length != 1)
                    return false;
                var loop = target.GetLoop(face.Loops[0]);
                if (!Walked(loop, support.ActiveSurfaceBounds, face.SurfaceLabel is SphereFaceLabel))
                {
                    if (!TryReadRoundCap(target, face, loop, new(i), origin, solid ? outward[i] : null, ref size, out pieces[i]) &&
                        !TryReadContour(target, face, loop, new(i), origin, solid ? outward[i] : null, ref size, out pieces[i]))
                        return false;
                    continue;
                }
                if (face.SurfaceLabel is CylinderFaceLabel or ConeFaceLabel)
                {
                    if (!TryReadProofWall(face, new(i), origin, solid ? outward[i] : null, budget, token,
                            ref size, out pieces[i]))
                        return false;
                    continue;
                }
                if (face.SurfaceLabel is SphereFaceLabel or TorusFaceLabel)
                {
                    try
                    {
                        if (!ClearanceRound.TryRead(face, origin, ref size, out var round, out var allowance))
                            return false;
                        pieces[i] = new(new(i), [], allowance, solid ? outward[i] : null, default, round);
                        continue;
                    }
                    catch (Exception failure) when (failure is ArgumentException or ArithmeticException or NotSupportedException)
                    {
                        return false;
                    }
                }
                if (face.Plane is null && face.SurfaceLabel is null &&
                    face.ProceduralBlend is null && face.ProceduralSweep is null)
                {
                    var spans = ClearancePatch.ReadSpans(support, origin, budget, token, ref size);
                    if (spans is null)
                        return false;
                    pieces[i] = new(new(i), [], 0, solid ? outward[i] : null, default, Spans: spans);
                    continue;
                }
                if (support.DegreeU != 1 || support.DegreeV != 1 || support.ControlPoints.Length != 4 || !support.Weights.IsEmpty)
                    return false;
                var net = support.ControlPoints;
                var u = net[2].OffsetFrom(net[0]);
                var v = net[1].OffsetFrom(net[0]);
                if (!u.Cross(v).TryGetLengthAndDirection(out _, out var normal))
                    return false;
                // A declared affine plane also carries rounding from its chart placement.
                // The support has four corners and no interior coefficient in either case.
                if (face.Plane is null && (net[3].OffsetFrom(net[2]) != v || net[3].OffsetFrom(net[1]) != u))
                    return false;
                var points = new Vector3d[4];
                var largest = origin.MaximumMagnitude;
                for (var j = 0; j < 4; j++)
                {
                    largest = Math.Max(largest, net[j].MaximumMagnitude);
                    points[j] = net[j].OffsetFrom(origin);
                    if (!points[j].IsFinite)
                        return false;
                }
                var relative = points.Max(p => p.MaximumMagnitude);
                // For a bilinear, unweighted chart the four Cartesian coefficients are
                // stored directly. Enclose the chart placement and change of origin,
                // including the translated coefficient quotient (distance_bound.rs).
                var error = CertifiedGeometry.Gamma(8) * (largest + 1);
                if (!(error < 1))
                    return false;
                var padding = (error * (1 + relative) / (1 - error) + CertifiedGeometry.Gamma(2) * relative) *
                    (1 + CertifiedGeometry.Gamma(8));
                foreach (var p in points)
                    size = Math.Max(size, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z) + 3 * padding);
                pieces[i] = new(new(i), points, padding, solid ? outward[i] : null, normal);
            }
            if (!double.IsFinite(size) || !double.IsFinite(zone))
                return false;
            result = new(target, origin, solid, zone, pieces, size, budget, token);
            return true;
        }

        internal static bool Walked(BrepLoop loop, Bounds2d box, bool poles)
        {
            if (loop.TrimCount != 4)
                return false;
            Point3d[] uv =
            [
                new(box.Min.X, box.Min.Y, 0), new(box.Max.X, box.Min.Y, 0),
                new(box.Max.X, box.Max.Y, 0), new(box.Min.X, box.Max.Y, 0)
            ];
            var previous = -1;
            var first = -1;
            var sides = 0;
            var walkedEdge = false;
            for (var i = 0; i < 4; i++)
            {
                var trim = loop.GetTrim(i);
                walkedEdge |= trim.Edge.HasValue;
                if (!trim.Edge.HasValue && !(poles && trim.SingularVertex.HasValue))
                    return false;
                var ends = trim.ParameterCurve switch
                {
                    LineSegment3d line => (line.Start, line.End),
                    BSplineCurve { Degree: 1 } spline when spline.ControlPoints.Length == 2 && spline.Weights.IsEmpty =>
                        (spline.ControlPoints[0], spline.ControlPoints[1]),
                    BSplineCurve2d { Degree: 1 } uvLine when uvLine.ControlPoints.Length == 2 =>
                        (Lift(uvLine.ControlPoints[0]), Lift(uvLine.ControlPoints[1])),
                    _ => ((Point3d, Point3d)?)null,
                };
                if (ends is not { } pair)
                    return false;
                var a = Array.IndexOf(uv, trim.IsReversed ? pair.Item2 : pair.Item1);
                var b = Array.IndexOf(uv, trim.IsReversed ? pair.Item1 : pair.Item2);
                if (a < 0 || b < 0 || i > 0 && previous != a || (a + 1) % 4 != b)
                    return false;
                if (i == 0)
                    first = a;
                previous = b;
                sides |= 1 << a;
            }
            return walkedEdge && sides == 15 && first == previous;

            static Point3d Lift(Point2d point) => new(point.X, point.Y, 0);
        }

        internal ClearanceView? Seen(Point3d center, double fine)
        {
            var x = World(center);
            var near = .1 * fine + 2 * Zone;
            var feet = new List<(double Distance, double Square, ClearanceView View)>();
            var least = double.PositiveInfinity;
            foreach (var piece in pieces)
            {
                token.ThrowIfCancellationRequested();
                if (Foot(x, piece.Face) is not { } hit)
                    return null;
                var off = center.OffsetFrom(hit.Point.OffsetFrom(origin).AsPoint());
                var distance = Math.Sqrt(off.LengthSquared);
                if (!double.IsFinite(distance))
                    return null;
                var square = distance;
                var away = off;
                var signed = distance;
                var normal = piece.Normal;
                if (piece.Round is { } round && !round.TryNormal(hit.Point, out normal))
                    return null;
                if (piece.Frustum is { } wall && !wall.TryNormal(hit.Point, out normal))
                    return null;
                if (piece.Spans is not null && hit.SurfaceParameters is { } uv)
                    body.GetFace(piece.Face).Surface.TryEvaluateNormal(uv.X, uv.Y, out normal);
                if (piece.Reversed is { } reversed && normal != default)
                {
                    if (reversed)
                        normal = normal.Scale(-1);
                    var projection = off.Dot(normal);
                    square = Math.Abs(projection);
                    if (projection < 0)
                    {
                        signed = -distance;
                        away = off.Scale(-1);
                    }
                }
                if (!TryClearanceDirection(away, out var unit))
                    unit = normal == default ? new(0, 0, 1) : normal;
                least = Math.Min(least, distance);
                feet.Add((distance, square, new(signed, unit)));
            }
            var best = double.NegativeInfinity;
            var direction = double.NaN;
            Vector3d selected = default;
            foreach (var foot in feet)
                if (foot.Distance <= least + near && foot.Square > best)
                {
                    best = foot.Square;
                    selected = foot.View.Away;
                    direction = foot.View.Distance;
                }
            return double.IsFinite(direction) ? new(direction < 0 ? -least : least, selected) : null;
        }

        private BrepClosestPoint? Foot(Point3d point, BrepFaceId face)
        {
            try
            {
                // Target::seen and Work::measured need the same closest station.
                // TryRead has checked the entire pole-to-pole chart and analytic
                // definition. The radial foot is on this face even at the seam.
                if (pieces[face.Index].Round is { Major: 0 } &&
                    body.GetFace(face).SurfaceLabel is SphereFaceLabel sphere)
                    return FullSphereFoot(sphere, face, point);
                if (pieces[face.Index].Frustum is { } wall)
                    return wall.Foot(point, face);
                if (pieces[face.Index].Cap is { } cap)
                    return cap.Foot(point, face);
                return body.ClosestPointOnFace(face, point, body.Tolerance);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }

        internal bool? Inside(Point3d point)
        {
            token.ThrowIfCancellationRequested();
            if (!Solid)
                return false;
            var classification = body.ClassifyPoint(World(point), true, body.Tolerance, body.Tolerance);
            return classification.Region is { } region ? !body.GetRegion(region).IsVoid : null;
        }

        internal double? Measured(Point3d point, int side)
        {
            var at = World(point);
            var least = double.PositiveInfinity;
            foreach (var piece in pieces)
            {
                token.ThrowIfCancellationRequested();
                if (Foot(at, piece.Face) is not { } witness)
                    return null;
                least = Math.Min(least, witness.Distance);
            }
            if (!double.IsFinite(least))
                return null;
            return Inside(point) switch
            {
                true when least > 0 => -least,
                true or false => least,
                null when least <= 2 * Zone => side * least,
                _ => null,
            };
        }

        // A search direction is only a proposal. The rounded support inequality
        // is recomputed for that plane and is the sole acceptance criterion.
        internal ClearanceNear[] NotClear(FormLimitCage.FormLimitCell cell, ClearanceNear[] near, double want, double fine)
        {
            var points = Array.ConvertAll(cell.Controls, p => p.OffsetFrom(default));
            var strip = Math.Min(16e-9 * size, Zone);
            var kept = new List<ClearanceNear>();
            var bend = cell.Bend();
            var visited = 0;
            var pending = new Stack<ClearanceNear>(near);
            while (pending.TryPop(out var next))
            {
                if ((visited++ & 63) == 0)
                    token.ThrowIfCancellationRequested();
                var (face, hint, patch, leaf) = next;
                var piece = pieces[face];
                var hull = leaf?.Hull ?? piece.Round?.Patches[patch] ?? piece.Hull;
                var off = cell.Error + (leaf?.Widening ?? piece.Widening);
                var by = off + strip + CertifiedGeometry.Gamma(40) * (size + off + want);
                if (Enough(hint))
                    continue;
                if (piece.Round is { } round)
                {
                    var middle = default(Vector3d);
                    foreach (var point in points)
                        middle = middle.Add(point);
                    middle = middle.Divide(points.Length);
                    if (round.TryDirection(middle, out var proposal) && Enough(proposal))
                        continue;
                }
                if (piece.Frustum is { } wall && Enough(wall.Propose(points)))
                    continue;
                if (piece.Disk is { } disk && Enough(disk.Propose(points)))
                    continue;
                var direction = Between(points, hull, want + 1.8 * by, hint);
                if (Enough(direction))
                    continue;
                // target.rs::not_clear. Halve an unseparated, looser
                // target before charging a split to the limit surface.
                if (leaf is not null && leaf.Loose(Math.Max(fine, bend)) && leaf.Halves(budget) is { } halves)
                {
                    foreach (var child in halves)
                        pending.Push(new(face, direction, patch, child));
                }
                else
                    kept.Add(new(face, direction, patch, leaf));

                bool Enough(Vector3d axis)
                {
                    var length = Math.Sqrt(axis.LengthSquared) * (1 + CertifiedGeometry.Gamma(4));
                    if (!(length > 0 && double.IsFinite(length)))
                        return false;
                    var low = Minimum(points, axis).Projection;
                    var gap = low + Minimum(hull, axis.Scale(-1)).Projection;
                    if (piece.Round is { } support)
                        gap = Math.Max(gap, low - support.Reach(axis));
                    if (piece.Frustum is { } frustum)
                        gap = Math.Max(gap, low - frustum.Reach(axis));
                    if (piece.Disk is { } boundary)
                        gap = Math.Max(gap, low - boundary.Reach(axis));
                    var slack = (Math.Abs(axis.X) + Math.Abs(axis.Y) + Math.Abs(axis.Z)) * by;
                    var lower = (gap - slack) / length * (1 - CertifiedGeometry.Gamma(2));
                    return double.IsFinite(lower) && lower >= want;
                }
            }
            return [.. kept];
        }

        private static (double Projection, Vector3d Point) Minimum(Vector3d[] hull, Vector3d axis)
        {
            var least = double.PositiveInfinity;
            Vector3d at = default;
            foreach (var point in hull)
            {
                var value = point.Dot(axis);
                if (value < least)
                {
                    least = value;
                    at = point;
                }
            }
            return (least, at);
        }

        // separate.rs::between. The simplex lives in the hull difference. Its nearest
        // point supplies the next direction, never an outward lower bound by itself.
        internal static Vector3d Between(Vector3d[] a, Vector3d[] b, double want, Vector3d hint)
        {
            var best = double.NegativeInfinity;
            Vector3d direction = default;
            var toward = hint.LengthSquared == 0 ? a[0].Subtract(b[0]) : hint;
            if (toward.LengthSquared == 0)
                toward = new(0, 0, 1);
            Span<Vector3d> simplex = stackalloc Vector3d[4];
            var count = 0;
            for (var step = 0; step < 24; step++)
            {
                var length = Math.Sqrt(toward.LengthSquared);
                if (!(length > 0 && double.IsFinite(length)))
                    break;
                var u = toward.Divide(length);
                var (low, p) = Minimum(a, u);
                var (high, q) = Minimum(b, u.Scale(-1));
                var gap = low + high;
                if (gap > best)
                    (best, direction) = (gap, u);
                if (best >= want || step > 0 && (double.IsFinite(want) && length < want || length - gap <= 1e-9 * length))
                    break;
                simplex[count++] = p.Subtract(q);
                if (!ClosestSimplex(simplex, ref count, out toward))
                    break;
            }
            return direction;
        }

        private readonly record struct Nearest(Vector3d Point, Vector3d A, Vector3d B, Vector3d C, int Count);

        private static bool ClosestSimplex(Span<Vector3d> points, ref int count, out Vector3d toward)
        {
            var a = points[0];
            var b = count >= 2 ? points[1] : default;
            var c = count >= 3 ? points[2] : default;
            var d = count >= 4 ? points[3] : default;
            Nearest? kept = count switch
            {
                1 => new Nearest(a, a, default, default, 1),
                2 => Segment(a, b),
                3 => Triangle(a, b, c),
                _ => null,
            };
            if (count == 4)
            {
                TrySide(a, b, c, d);
                TrySide(a, b, d, c);
                TrySide(a, c, d, b);
                TrySide(b, c, d, a);
            }
            toward = default;
            if (kept is not { } nearest)
                return false;
            toward = nearest.Point;
            count = nearest.Count;
            points[0] = nearest.A;
            points[1] = nearest.B;
            points[2] = nearest.C;
            return true;

            void TrySide(Vector3d p, Vector3d q, Vector3d r, Vector3d apex)
            {
                var normal = q.Subtract(p).Cross(r.Subtract(p));
                if (p.Dot(normal) * apex.Subtract(p).Dot(normal) >= 0)
                {
                    var found = Triangle(p, q, r);
                    if (!kept.HasValue || found.Point.LengthSquared < kept.Value.Point.LengthSquared)
                        kept = found;
                }
            }
        }

        private static Nearest Segment(Vector3d a, Vector3d b)
        {
            var ab = b.Subtract(a);
            var along = -a.Dot(ab);
            var whole = ab.LengthSquared;
            if (along <= 0 || whole <= 0)
                return new(a, a, default, default, 1);
            if (along >= whole)
                return new(b, b, default, default, 1);
            return new(a.Add(ab.Scale(along / whole)), a, b, default, 2);
        }

        private static Nearest Triangle(Vector3d a, Vector3d b, Vector3d c)
        {
            var normal = b.Subtract(a).Cross(c.Subtract(a));
            var square = normal.LengthSquared;
            if (square > 0 && a.Cross(b).Dot(normal) >= 0 && b.Cross(c).Dot(normal) >= 0 && c.Cross(a).Dot(normal) >= 0)
                return new(normal.Scale(a.Dot(normal) / square), a, b, c, 3);
            return Nearer(Nearer(Segment(a, b), Segment(b, c)), Segment(c, a));

            static Nearest Nearer(Nearest x, Nearest y) => y.Point.LengthSquared < x.Point.LengthSquared ? y : x;
        }
    }

    private sealed record ClearancePiece(BrepFaceId Face, Vector3d[] Hull, double Widening, bool? Reversed, Vector3d Normal,
        ClearanceRound? Round = null, ClearancePatch[]? Spans = null, ClearanceDisk? Disk = null,
        ClearanceFrustum? Frustum = null, ClearanceCap? Cap = null);
}
