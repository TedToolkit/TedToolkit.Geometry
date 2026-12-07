// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the spatial seam-contact search in topology/face/p4.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private bool TryReadLiftedSeamCrossings(BrepFaceId face, SurfaceParameterAxis axis, BrepFace source, Bounds2d domain,
        List<FaceSeamCrossing> crossings, bool deferTransverseSeam, Dictionary<BrepEdgeId, ParameterInterval>? coincident,
        CancellationToken cancellationToken)
    {
        if (!TryReadSeamVertices(source, axis, domain, crossings, lifted: true, deferTransverseSeam, cancellationToken, coincident) ||
            !TryGetFaceSeamContacts(face, axis, out var contacts, cancellationToken))
            return false;

        var surface = source.Surface;
        var fixedU = axis == SurfaceParameterAxis.U;
        var fixedRange = fixedU ? domain.U : domain.V;
        var varyingRange = fixedU ? domain.V : domain.U;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var edgeIds = contacts.Select(contact => contact.Edge).ToHashSet();
        var occurrences = new Dictionary<BrepEdgeId, (BrepTrim Trim, int LoopIndex)>();
        for (var loopIndex = 0; loopIndex < source.Loops.Length; loopIndex++)
        {
            var loop = GetLoop(source.Loops[loopIndex]);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is { } id && edgeIds.Contains(id) && !occurrences.TryAdd(id, (trim, loopIndex)))
                    return false;
            }
        }
        foreach (var contact in contacts)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(contact.Edge);
            var tolerance = Math.Max(Tolerance, edge.Tolerance);
            var parameterResolution = 1e-10 * Math.Max(edge.Interval.Length, edge.Interval.MaximumMagnitude);
            if (crossings.Any(crossing => (crossing.Vertex is { } vertex ? edge.StartVertex == vertex || edge.EndVertex == vertex :
                    crossing.Edge == contact.Edge && Math.Abs(crossing.Parameter - contact.EdgeParameter) <= parameterResolution) &&
                    crossing.Point.OffsetFrom(contact.Point).Length <= tolerance))
                continue;
            if (!occurrences.TryGetValue(contact.Edge, out var occurrence))
                return false;
            FaceSeamCrossing? match = null;
            var uv = occurrence.Trim.ParameterCurve;
            var spline = BrepCurveGeometry.ToBoundedSpline(uv, new(uv.DomainStart, uv.DomainEnd), resolution);
            var matched = edge.Interval.HasSameBounds(spline.DomainStart, spline.DomainEnd);
            var fraction = (contact.EdgeParameter - edge.Interval.Min) / edge.Interval.Length;
            var guessParameter = matched ? contact.EdgeParameter : double.Lerp(spline.DomainStart, spline.DomainEnd, fraction);
            var guess = spline.Evaluate(guessParameter);
            var coordinate = fixedU ? guess.X : guess.Y;
            var turns = Math.Round((coordinate - fixedRange.Min) / fixedRange.Length);
            var value = Math.FusedMultiplyAdd(turns, fixedRange.Length, fixedRange.Min);
            var plane = fixedU ? new Plane3d(new(value, 0, 0), new(1, 0, 0)) : new(new(0, value, 0), new(0, 1, 0));
            foreach (var hit in spline.IntersectPlane(plane, coplanarTolerance: resolution))
            {
                var station = hit.Parameters.Min;
                if (hit.IsRange || ReadCrossing(station, hit.Point) is not { } candidate)
                    continue;
                if (match.HasValue)
                    return false;
                match = candidate;
            }
            // Near an interior knot the plane classifier can absorb a crossing into
            // its distance band. Reuse the spatial contact when both UV sides prove a crossing.
            if (!match.HasValue && Math.Abs(coordinate - value) <= resolution && CrossesAtContact())
                match = ReadCrossing(guessParameter, guess);
            if (match is not { } crossing)
                return false;
            crossings.Add(crossing);

            FaceSeamCrossing? ReadCrossing(double parameter, Point3d uvPoint)
            {
                if (!(parameter > spline.DomainStart && parameter < spline.DomainEnd))
                    return null;
                var roundoff = 32 * (double.BitIncrement(1d) - 1) *
                    Math.Max(spline.DomainEnd - spline.DomainStart, Math.Abs(parameter));
                foreach (var knot in spline.Knots)
                {
                    if (!(knot > spline.DomainStart && knot < spline.DomainEnd) || Math.Abs(knot - parameter) > roundoff)
                        continue;
                    var left = spline.Evaluate(knot, SplineKnotSide.Left);
                    var right = spline.Evaluate(knot, SplineKnotSide.Right);
                    if (left.OffsetFrom(uvPoint).Length > resolution || right.OffsetFrom(uvPoint).Length > resolution ||
                        Math.Abs((fixedU ? right.X : right.Y) - value) > resolution)
                        continue;
                    parameter = knot;
                    uvPoint = right;
                    break;
                }
                var varying = fixedU ? uvPoint.Y : uvPoint.X;
                if (!deferTransverseSeam && !varyingRange.Contains(varying))
                    return null;
                var mapped = matched ? parameter : edge.Interval.Evaluate((parameter - spline.DomainStart) / (spline.DomainEnd - spline.DomainStart));
                var modeled = deferTransverseSeam ? PeriodicParameterMath.WrapInto(varying, varyingRange) : varying;
                var point = fixedU ? surface.Evaluate(fixedRange.Min, modeled) : surface.Evaluate(modeled, fixedRange.Min);
                if (contact.Point.OffsetFrom(point).Length > tolerance || edge.Curve.Evaluate(mapped).OffsetFrom(point).Length > tolerance ||
                    edge.Curve.Evaluate(mapped, SplineKnotSide.Left).OffsetFrom(point).Length > tolerance)
                    return null;
                // A fitted trim may reach the seam before or after its spatial edge.
                // For a singly used edge, move the trim station to the spatial cut
                // so neither child retains a crossing inside its modeled interval.
                var slack = 64 * (double.BitIncrement(1d) - 1) *
                    Math.Max(edge.Interval.Length, edge.Interval.MaximumMagnitude);
                if (matched && Math.Abs(mapped - contact.EdgeParameter) > slack && GetRadialEdgeUses(contact.Edge).Length == 1)
                {
                    var endpoint = fixedU ? new Point3d(value, varying, 0) : new(varying, value, 0);
                    return new(contact.Edge, contact.EdgeParameter, varying, point, occurrence.LoopIndex, LiftedTrim: (parameter, endpoint));
                }
                return new(contact.Edge, mapped, varying, point, occurrence.LoopIndex);
            }

            bool CrossesAtContact()
            {
                var left = spline.EvaluateJet(guessParameter, SplineKnotSide.Left).FirstDerivative;
                var right = spline.EvaluateJet(guessParameter, SplineKnotSide.Right).FirstDerivative;
                var a = fixedU ? left.X : left.Y;
                var b = fixedU ? right.X : right.Y;
                if (!double.IsFinite(a) || !double.IsFinite(b) || a == 0 || b == 0 || Math.Sign(a) != Math.Sign(b))
                    return false;
                var room = Math.Min(guessParameter - spline.DomainStart, spline.DomainEnd - guessParameter);
                var step = Math.Max(8 * resolution / Math.Min(Math.Abs(a), Math.Abs(b)), 1e-13 * (spline.DomainEnd - spline.DomainStart));
                if (!(step < room))
                    return false;
                var before = spline.Evaluate(guessParameter - step);
                var after = spline.Evaluate(guessParameter + step);
                var sign = Math.Sign(a);
                return sign * ((fixedU ? before.X : before.Y) - value) < -resolution &&
                    sign * ((fixedU ? after.X : after.Y) - value) > resolution;
            }
        }
        return true;
    }

    private bool TryAlignLiftedTrimCuts(BrepFace face, List<FaceSeamCrossing> crossings, double resolution, out Brep body,
        CancellationToken cancellationToken)
    {
        body = this;
        var retimed = crossings.Where(crossing => crossing.LiftedTrim.HasValue).Select(crossing => crossing.Edge).ToHashSet();
        if (retimed.Count == 0)
            return true;
        var contacts = crossings.Where(crossing => crossing.Vertex is null).ToLookup(crossing => crossing.Edge);

        var loops = (BrepLoop[])_loops.Clone();
        foreach (var id in face.Loops)
        {
            var loop = GetLoop(id);
            BrepTrim[]? trims = null;
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } edge || !retimed.Contains(edge))
                    continue;
                var sites = contacts[edge].OrderBy(crossing => crossing.Parameter).ToArray();
                var range = GetEdge(edge).Interval;
                var spline = BrepCurveGeometry.ToBoundedSpline(trim.ParameterCurve, range, resolution);
                var pieces = new BSplineCurve[sites.Length + 1];
                var uvStart = range.Min;
                var edgeStart = range.Min;
                for (var j = 0; j < pieces.Length; j++)
                {
                    var uvEnd = j < sites.Length ? sites[j].LiftedTrim?.Parameter ?? sites[j].Parameter : range.Max;
                    var edgeEnd = j < sites.Length ? sites[j].Parameter : range.Max;
                    if (uvEnd <= uvStart || edgeEnd <= edgeStart)
                        return false;
                    var piece = spline.Extract(new(uvStart, uvEnd)).Reparameterize(new(edgeStart, edgeEnd));
                    if (j > 0 && sites[j - 1].LiftedTrim is { } start)
                        piece = TranslateUvSpline(piece, default, start.Point);
                    if (j < sites.Length && sites[j].LiftedTrim is { } end)
                        piece = TranslateUvSpline(piece, default, end.Point, reversed: true);
                    pieces[j] = piece;
                    uvStart = uvEnd;
                    edgeStart = edgeEnd;
                }
                trims ??= Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                trims[i] = trim with { ParameterCurve = JoinConsecutiveClampedSpans(pieces) };
            }
            if (trims is not null)
                loops[id.Index] = new(trims, loop.Vertex);
        }
        body = new(_vertices, _edges, loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return true;
    }

    private static BrepTrim WrapLiftedSeamTrim(BrepTrim trim, bool fixedU, ParameterInterval wrap, double resolution)
    {
        var uv = trim.ParameterCurve;
        var middle = uv.Evaluate(double.Lerp(uv.DomainStart, uv.DomainEnd, .5));
        var coordinate = fixedU ? middle.X : middle.Y;
        var turns = Math.Floor((coordinate - wrap.Min) / wrap.Length);
        if (turns == 0)
            return trim;

        var domain = new ParameterInterval(uv.DomainStart, uv.DomainEnd);
        var spline = BrepCurveGeometry.ToBoundedSpline(uv, domain, resolution);
        var shift = -turns * wrap.Length;
        var wrapped = TranslateUvSpline(spline, fixedU ? new(shift, 0) : new(0, shift));
        return trim with { ParameterCurve = wrapped.Reparameterize(domain) };
    }

    private readonly record struct FaceSeamCrossing(BrepEdgeId Edge, double Parameter, double Along, Point3d Point, int LoopIndex,
        BrepVertexId? Vertex = null, (double Parameter, Point3d Point)? LiftedTrim = null);
}
