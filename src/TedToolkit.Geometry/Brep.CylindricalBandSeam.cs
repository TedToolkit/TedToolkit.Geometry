// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/seam_turn.rs for cylindrical bands with split end rims.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Moves a cylindrical band's seam to a given radial direction and rejoins its old rim breaks.</summary>
    /// <param name="face">The cylindrical face in this body.</param>
    /// <param name="radialDirection">A finite direction whose projection perpendicular to the cylinder axis is nonzero.</param>
    /// <param name="body">The new snapshot on success, or this snapshot when the seam cannot move.</param>
    /// <param name="cancellationToken">Cancels boundary recognition and rebuilding.</param>
    /// <returns>True when the support and its trims have been reparameterized without changing the solid.</returns>
    /// <remarks>Supports a full labeled cylinder with circular end rims shared by planar faces or by curved
    /// faces with exact parameter-matched trims. Interior loops can interrupt the seam at two crossings
    /// or along an existing ruling edge. A cutout joined to a rim can shorten the seam.
    /// A former seam vertex is joined away only when its two rim arcs share a
    /// neighboring loop and the vertex has no other incident geometry or attribute. Edge and vertex IDs
    /// can change when the rims are rebuilt.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is invalid.</exception>
    /// <exception cref="ArgumentException">The direction is nonfinite or does not define a ruling.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public bool TryMoveCylindricalBandSeam(BrepFaceId face, Vector3d radialDirection, out Brep body,
        CancellationToken cancellationToken = default) => TryMoveAnalyticBandSeam(face, radialDirection, conical: false, out body,
            cancellationToken);

    /// <summary>Moves a conical band's seam to a given radial direction and rejoins its old rim breaks.</summary>
    /// <param name="face">The conical face in this body.</param>
    /// <param name="radialDirection">A finite direction whose projection perpendicular to the cone axis is nonzero.</param>
    /// <param name="body">The reparameterized snapshot on success. Otherwise, the input snapshot.</param>
    /// <param name="cancellationToken">Cancels boundary recognition and rebuilding.</param>
    /// <returns>True when the support and trims have a new parameterization that preserves the solid.</returns>
    /// <remarks>Supports a full labeled frustum with circle rims and the trim configurations supported for cylindrical bands.</remarks>
    /// <inheritdoc cref="TryMoveCylindricalBandSeam" path="/exception"/>
    public bool TryMoveConicalBandSeam(BrepFaceId face, Vector3d radialDirection, out Brep body,
        CancellationToken cancellationToken = default) => TryMoveAnalyticBandSeam(face, radialDirection, conical: true, out body,
            cancellationToken);

    private bool TryMoveAnalyticBandSeam(BrepFaceId face, Vector3d radialDirection, bool conical, out Brep body,
        CancellationToken cancellationToken)
    {
        var source = RequireFaceForQuery(face);
        if (!radialDirection.TryNormalizeDirection(out var direction))
            throw new ArgumentException("Supply a finite nonzero direction.", nameof(radialDirection));
        cancellationToken.ThrowIfCancellationRequested();
        body = this;
        var cylinder = conical ? null : ReadSeamCylinder(source);
        var cone = conical && source.SurfaceLabel is ConeFaceLabel { HalfAngleRadians: not 0 } label ? label : null;
        var placement = cylinder?.Frame ?? cone?.Frame;
        if (placement is not { } frame || !TryReadSeamBandChart(source, out var surface, out var swapped))
            return false;
        if (ReadBandSeamParameter(surface, frame, direction, cylinder?.Radius) is not { } u ||
            MoveSplitAnalyticBandSeam(face, frame, surface, swapped, u, cancellationToken) is not { } moved)
            return false;
        body = moved;
        return true;
    }

    private double? ReadBandSeamParameter(BSplineSurface surface, Frame3d frame, Vector3d radialDirection, double? constantRadius)
    {
        var axis = frame.ZAxis;
        var cross = axis.Cross(radialDirection);
        if (cross.Length <= 1.7763568394002505e-15 || !cross.Cross(axis).TryNormalizeDirection(out var radial))
            throw new ArgumentException("The direction needs a nonzero component perpendicular to the band's axis.", nameof(radialDirection));
        var bounds = surface.ActiveSurfaceBounds;
        var ring = surface.CreateIsoCurveAtV(bounds.V.Min);
        var start = ring.Evaluate(bounds.U.Min);
        var radius = ReadRadius(start);
        if (!(radius > Tolerance))
        {
            ring = surface.CreateIsoCurveAtV(bounds.V.Max);
            start = ring.Evaluate(bounds.U.Min);
            radius = ReadRadius(start);
            if (!(radius > Tolerance))
                return null;
        }
        var station = start.GetSignedProjection(frame.Origin, axis);
        var point = frame.Origin.Along(axis, station).Along(radial, radius);
        if (start.OffsetFrom(point).Length <= Tolerance ||
            FindInteriorRimParameter(new(ring, bounds.U, null, null), point, Tolerance) is not { } u)
            return null;
        // A root rounded to the wrong side of an existing knot would introduce
        // a tiny span when the closed circle is restarted at that parameter.
        return SnapCylinderSeamParameter(ring, bounds.U, u, point, Tolerance);

        double ReadRadius(Point3d point) => constantRadius ?? point.OffsetFrom(frame.Origin).Cross(axis).Length;
    }

    private static double SnapCylinderSeamParameter(BSplineCurve curve, ParameterInterval interval, double parameter,
        Point3d point, double tolerance)
    {
        var resolution = 32 * (double.BitIncrement(1d) - 1) * Math.Max(interval.Length, interval.MaximumMagnitude);
        foreach (var knot in curve.Knots)
            if (interval.Min < knot && knot < interval.Max && Math.Abs(knot - parameter) <= resolution &&
                curve.Evaluate(knot).OffsetFrom(point).Length <= tolerance)
                return knot;
        return parameter;
    }

    private static CylinderSurface3d? ReadSeamCylinder(BrepFace face) => face.SurfaceLabel switch
    {
        CylinderFaceLabel cylinder => new(cylinder.Frame, cylinder.Radius),
        ConeFaceLabel { HalfAngleRadians: 0 } cylinder => new(cylinder.Frame, cylinder.RadiusAtOrigin),
        _ => null,
    };

    internal bool TryReadCylindricalBandSeamDirection(BrepFaceId id, out Vector3d direction)
    {
        direction = default;
        var face = GetFace(id);
        return ReadSeamCylinder(face) is { } cylinder && TryReadBandSeamDirection(face, cylinder.Frame, out direction);
    }

    private static bool TryReadBandSeamDirection(BrepFace face, Frame3d frame, out Vector3d direction)
    {
        direction = default;
        if (!TryReadSeamBandChart(face, out var chart, out _))
            return false;
        var domain = chart.ActiveSurfaceBounds;
        var axis = frame.ZAxis;
        return At(domain.V.Min).TryNormalizeDirection(out direction) || At(domain.V.Max).TryNormalizeDirection(out direction);

        Vector3d At(double height)
        {
            var offset = chart.Evaluate(domain.U.Min, height).OffsetFrom(frame.Origin);
            return offset.Subtract(axis.Scale(offset.Dot(axis)));
        }
    }

    private static bool TryReadSeamBandChart(BrepFace face, out BSplineSurface chart, out bool swapped)
    {
        chart = face.Surface;
        swapped = chart.DegreeU == 1 && chart.ControlPointCountU == 2 && chart.DegreeV > 1;
        if (swapped)
            chart = chart.SwapUV();
        return !face.Loops.IsEmpty && face.ProceduralBlend is null && face.ProceduralSweep is null &&
            chart.DegreeU > 1 && chart.DegreeV == 1 && chart.ControlPointCountV == 2;
    }

    private Brep? MoveSplitAnalyticBandSeam(BrepFaceId wall, Frame3d frame, BSplineSurface chart, bool swapped,
        double parameter, CancellationToken cancellationToken)
    {
        if (!IsManifoldSolid || chart.MoveClosedUSeam(parameter) is not { } turned)
            return null;
        try
        {
            var opened = OpenInterruptedBandSeam(wall, chart, swapped, cancellationToken, out var oldBreaks);
            if (opened is not null)
            {
                var source = opened.PrepareBandSeamOpenings(wall, chart, swapped, parameter, cancellationToken, out var cuts);
                if (source?.RebuildAnalyticBandSeam(wall, frame, chart, turned, swapped, parameter, cuts, oldBreaks,
                        cancellationToken) is { } moved)
                    return moved;
            }
            return MoveBandSeamAcrossRimCutouts(wall, frame, chart, turned, swapped, parameter, cancellationToken);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }

    private Brep? RebuildAnalyticBandSeam(BrepFaceId wall, Frame3d frame, BSplineSurface chart,
        BSplineSurface turned, bool swapped, double parameter, IReadOnlyDictionary<BrepLoopId, BandSeamOpening> cuts,
        BrepVertexId[] oldBreaks, CancellationToken cancellationToken)
    {
        var face = GetFace(wall);
        var wallLoop = face.Loops[0];
        var bounds = chart.ActiveSurfaceBounds;
        var domain = turned.ActiveSurfaceBounds;
        var angular = bounds.U;
        var epsilon = 1e-11 * angular.Length;
        var lower = new List<CylindricalSeamArc>();
        var upper = new List<CylindricalSeamArc>();
        BrepEdgeId seamId;
        var vertices = _vertices.ToList();
        var edges = _edges.ToList();
        var replacements = new Dictionary<BrepLoopId, Dictionary<int, BrepTrim[]>>();
        var lowerUses = new List<BrepTrim>();
        var upperUses = new List<BrepTrim>();
        try
        {
            var loops = _loops.ToArray();
            if (!TryCarryBandSeamOpenings(face, loops, domain, swapped, cuts, cancellationToken, out var interruptions))
                return null;
            if (!TryReadSplitCylinderRims(wall, chart, swapped, lower, upper, cancellationToken, out seamId))
                return null;
            var seam = GetEdge(seamId);
            if (seam.MassAttribute.HasValue || seam.CurveLabel is not null)
                return null;
            if (BuildRim(lower, domain.V.Min, lowerUses) is not { } bottom ||
                BuildRim(upper, domain.V.Max, upperUses) is not { } top)
                return null;
            // Store the seam in the positive axial direction and preserve the natural face winding.
            var trims = new List<BrepTrim>(lowerUses.Count + upperUses.Count + 2);
            var ascending = new List<BrepTrim>();
            var descending = new List<BrepTrim>();
            var from = bottom;
            var station = domain.V.Min;
            var nextSeam = seamId;
            foreach (var cut in interruptions)
            {
                WriteSeamSegment(cut.LowVertex, cut.LowStation);
                ascending.AddRange(cut.AtMaximum);
                descending.AddRange(cut.AtMinimum.Reverse());
                from = cut.HighVertex;
                station = cut.HighStation;
            }
            WriteSeamSegment(top, domain.V.Max);
            trims.AddRange(lowerUses);
            trims.AddRange(ascending);
            for (var i = upperUses.Count - 1; i >= 0; i--)
                trims.Add(upperUses[i] with { IsReversed = true });
            descending.Reverse();
            trims.AddRange(descending);
            if (swapped)
            {
                trims.Reverse();
                for (var i = 0; i < trims.Count; i++)
                    trims[i] = trims[i] with { IsReversed = !trims[i].IsReversed };
            }
            loops[wallLoop.Index] = new(trims.ToArray());
            foreach (var (id, changes) in replacements)
            {
                var loop = GetLoop(id);
                var capUses = new List<BrepTrim>();
                for (var i = 0; i < loop.TrimCount; i++)
                    if (changes.TryGetValue(i, out var uses))
                        capUses.AddRange(uses);
                    else
                        capUses.Add(loop.GetTrim(i));
                loops[id.Index] = new(capUses.ToArray());
            }
            var faces = _faces.ToArray();
            var remainingLoops = face.Loops.ToArray().Where(id => !cuts.ContainsKey(id)).ToArray();
            if (PlaceTurnedBandFace(face, frame, chart, turned, swapped, parameter, remainingLoops) is not { } placed)
                return null;
            faces[wall.Index] = placed;
            var radial = new BrepEdgeUseReference[]?[edges.Count];
            for (var i = 0; i < _edges.Length; i++)
                if (GetAuthoredRadialUses(i) is { } cycle &&
                    !cycle.Any(use => use.Face == wall || replacements.ContainsKey(GetFace(use.Face).Loops[use.LoopIndex])))
                    radial[i] = cycle;
            var staged = new Brep([.. vertices], [.. edges], loops, faces, _shells, _regions, radial, tolerance: Tolerance);
            var result = BrepStitcher.KeepFaces(staged, Enumerable.Repeat(true, faces.Length).ToArray(),
                out _, out var vertexMap, keepRadialOrder: true);
            result = CleanBandSeamBreaks(result, oldBreaks, vertexMap, cancellationToken);
            return result.IsManifoldSolid && result.CheckTopology(cancellationToken).Length == 0 ? result : null;

            void WriteSeamSegment(BrepVertexId to, double endStation)
            {
                var interval = interruptions.Length == 0 ? seam.Interval : new(station, endStation);
                var curve = new LineSegment3d(vertices[from.Index].Point, vertices[to.Index].Point)
                    .ToBSplineCurve().Reparameterize(interval);
                var segment = seam with { Curve = curve, Interval = interval, StartVertex = from, EndVertex = to };
                if (nextSeam == seamId)
                    edges[seamId.Index] = segment;
                else
                    edges.Add(segment);
                ascending.Add(new(nextSeam, null, false, UvTrim(domain.U.Max, station, domain.U.Max, endStation, interval)));
                descending.Add(new(nextSeam, null, true, UvTrim(domain.U.Min, station, domain.U.Min, endStation, interval)));
                nextSeam = new(edges.Count);
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }

        BrepVertexId? BuildRim(List<CylindricalSeamArc> arcs, double station, List<BrepTrim> wallUses)
        {
            var ring = turned.CreateIsoCurveAtV(station);
            var segments = new List<(double Order, BrepTrim Trim)>();
            BrepVertexId? newSeam = null;
            if (arcs.Count == 1)
            {
                var arc = arcs[0];
                // A closed edge on one end needs exactly one topological vertex.
                if (CanRemoveOldRimVertex(arc.Start, seamId, arc.Edge, arc.Edge))
                {
                    var at = SeamVertex();
                    Replace(arc, [AddPiece(domain.U, at, at, arc, arc, arc)]);
                    wallUses.Add(segments[0].Trim);
                    return at;
                }
            }
            else
            {
                var a = arcs[^1];
                var b = arcs[0];
                if (CanMergeOldRimBreak(a, b, seamId))
                {
                    var head = a.CapForward ? a : b;
                    var tail = a.CapForward ? b : a;
                    Replace(tail, []);
                    EditRun(head with { Range = new(a.Range.Min, b.Range.Max + angular.Length), Start = a.Start, End = b.End }, a, b);
                    arcs.RemoveAt(arcs.Count - 1);
                    arcs.RemoveAt(0);
                }
            }
            foreach (var arc in arcs)
                EditRun(arc, arc);
            foreach (var item in segments.OrderBy(segment => segment.Order))
                wallUses.Add(item.Trim);
            return newSeam;

            void EditRun(CylindricalSeamArc arc, CylindricalSeamArc first, CylindricalSeamArc? second = null)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var split = parameter;
                if (split < arc.Range.Min - epsilon)
                    split += angular.Length;
                if (Math.Abs(split - arc.Range.Min) <= epsilon)
                    newSeam = arc.Start;
                else if (Math.Abs(split - arc.Range.Max) <= epsilon)
                    newSeam = arc.End;
                if (!(arc.Range.Min + epsilon < split && split < arc.Range.Max - epsilon))
                {
                    Replace(arc, [AddPiece(arc.Range, arc.Start, arc.End, arc, first, second)]);
                    return;
                }
                var vertex = SeamVertex();
                var a = AddPiece(new(arc.Range.Min, split), arc.Start, vertex, arc, first, second);
                var b = AddPiece(new(split, arc.Range.Max), vertex, arc.End, arc, first, second);
                Replace(arc, arc.CapForward ? [a, b] : [b, a]);
            }

            BrepVertexId SeamVertex()
            {
                if (newSeam is { } at)
                    return at;
                var id = new BrepVertexId(vertices.Count);
                vertices.Add(new(ring.Evaluate(domain.U.Min)) { Tolerance = Tolerance });
                newSeam = id;
                return id;
            }

            ParameterInterval Lift(ParameterInterval range)
            {
                var shift = -Math.Floor((range.Midpoint - domain.U.Min) / angular.Length) * angular.Length;
                return new(domain.U.Clamp(range.Min + shift), domain.U.Clamp(range.Max + shift));
            }

            BrepTrim AddPiece(ParameterInterval range, BrepVertexId start, BrepVertexId end, CylindricalSeamArc arc,
                CylindricalSeamArc first, CylindricalSeamArc? second)
            {
                var span = Lift(range);
                var edge = GetEdge(arc.Edge);
                var id = new BrepEdgeId(edges.Count);
                var piece = edge with { Curve = ring, Interval = span, StartVertex = start, EndVertex = end, RayTraversalIsReversed = false };
                edges.Add(piece);
                var wound = UvTrim(span.Min, station, span.Max, station, span);
                segments.Add((span.Min, new(id, null, false, wound)));
                var cap = GetFace(arc.CapFace);
                var uv = arc.Plane is { } plane ? ProjectControlBoundary(piece, plane, cap.NurbsForm.ActiveSurfaceBounds, id) :
                    CarryCylinderRimTrim(range, span, first, second, angular.Length, cap.NurbsForm.ActiveSurfaceBounds);
                return new(id, null, !arc.CapForward, uv);
            }

            void Replace(CylindricalSeamArc arc, BrepTrim[] uses)
            {
                if (!replacements.TryGetValue(arc.CapLoop, out var changes))
                    replacements.Add(arc.CapLoop, changes = []);
                changes.Add(arc.CapIndex, uses);
            }
        }

        BSplineCurve UvTrim(double a, double b, double c, double d, ParameterInterval span) =>
            new LineSegment3d(swapped ? new(b, a, 0) : new(a, b, 0), swapped ? new(d, c, 0) : new(c, d, 0))
                .ToBSplineCurve().Reparameterize(span);
    }

    private static BrepFace? PlaceTurnedBandFace(BrepFace face, Frame3d frame, BSplineSurface chart,
        BSplineSurface turned, bool swapped, double parameter, BrepLoopId[] loops)
    {
        var domain = turned.ActiveSurfaceBounds;
        if (!RadialAt(domain.V.Min).TryNormalizeDirection(out var unit) && !RadialAt(domain.V.Max).TryNormalizeDirection(out unit))
            return null;
        if (!Frame3d.TryReadOrthonormalAxes(frame.Origin, unit, frame.ZAxis.Cross(unit), out var placed))
            return null;
        IBrepFaceLabel? label = face.SurfaceLabel switch
        {
            ConeFaceLabel cone => cone with { Frame = placed },
            CylinderFaceLabel cylinder => cylinder with { Frame = placed },
            TorusFaceLabel torus => torus with { Frame = placed },
            _ => null,
        };
        if (label is null)
            return null;
        var form = turned;
        if (!ReferenceEquals(face.Surface, face.NurbsForm))
        {
            var natural = swapped ? face.NurbsForm.SwapUV() : face.NurbsForm;
            if (natural.ActiveSurfaceBounds.U != chart.ActiveSurfaceBounds.U ||
                natural.MoveClosedUSeam(parameter) is not { } movedForm)
                return null;
            form = movedForm;
        }
        Bounds2d? envelope = face.ModeledDomain.HasValue ? (swapped ? domain.Transpose() : domain) : null;
        return new(swapped ? form.SwapUV() : form, loops, face.FirstSideIsReversed, face.MassAttribute, envelope, label);

        Vector3d RadialAt(double height)
        {
            var point = turned.Evaluate(domain.U.Min, height).OffsetFrom(frame.Origin);
            return point.Subtract(frame.ZAxis.Scale(point.Dot(frame.ZAxis)));
        }
    }

    private bool TryReadSplitCylinderRims(BrepFaceId wall, BSplineSurface chart, bool swapped, List<CylindricalSeamArc> lower,
        List<CylindricalSeamArc> upper, CancellationToken cancellationToken, out BrepEdgeId seam)
    {
        var loop = GetLoop(GetFace(wall).Loops[0]);
        var bounds = chart.ActiveSurfaceBounds;
        var uResolution = 1e-11 * bounds.Width;
        var vResolution = 1e-11 * bounds.Height;
        seam = default;
        BrepEdgeId? near = null;
        BrepEdgeId? far = null;
        if (loop.TrimCount != loop.Edges.Length)
            return false;
        foreach (var use in loop.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = use.ParameterCurve;
            if (!IsAffineBooleanEdge(trim) &&
                (BrepCurveGeometry.ReadExactAffineSpline(trim, new(trim.DomainStart, trim.DomainEnd)) is not { } spline ||
                    !IsAffineBooleanEdge(spline)))
                return false;
            var (u0, v0) = Uv(trim.Evaluate(trim.DomainStart));
            var (u1, v1) = Uv(trim.Evaluate(trim.DomainEnd));
            if (NearU(u0, u1) && NearV(Math.Min(v0, v1), bounds.V.Min) && NearV(Math.Max(v0, v1), bounds.V.Max))
            {
                if (NearU(u0, bounds.U.Min) && near is null)
                    near = use.Edge;
                else if (NearU(u0, bounds.U.Max) && far is null)
                    far = use.Edge;
                else
                    return false;
                continue;
            }
            var row = NearV(v0, v1) && NearV(v0, bounds.V.Min) ? lower :
                NearV(v0, v1) && NearV(v0, bounds.V.Max) ? upper : null;
            if (row is null || GetEdge(use.Edge) is not { StartVertex: { } start, EndVertex: { } end } edge)
                return false;
            var radial = GetRadialEdgeUses(use.Edge);
            if (radial.Length != 2 || radial[0].Face == radial[1].Face || radial[0].Face != wall && radial[1].Face != wall)
                return false;
            var cap = radial[0].Face == wall ? radial[1] : radial[0];
            var capFace = GetFace(cap.Face);
            var plane = ReadJoinPlane(capFace);
            var capLoop = capFace.Loops[cap.LoopIndex];
            var capTrim = GetLoop(capLoop).GetTrim(cap.TrimIndex);
            var increases = u0 < u1;
            var span = new ParameterInterval(bounds.U.Clamp(Math.Min(u0, u1)), bounds.U.Clamp(Math.Max(u0, u1)));
            if (!(span.Length > uResolution) || edge.CurveLabel is not (null or Circle3d or CircularArc3d))
                return false;
            BSplineCurve? curvedTrim = null;
            if (plane is null)
            {
                // The wall's restarted chart only translates angular parameters. The neighbor's trim
                // can be carried through the same split if the old edge and the wall iso are aligned.
                var curve = capTrim.ParameterCurve;
                var rowStation = ReferenceEquals(row, lower) ? bounds.V.Min : bounds.V.Max;
                if (capFace.ProceduralSweep is not null || capFace.ProceduralBlend is not null ||
                    BrepCurveGeometry.ReadExactAffineSpline(curve, new(curve.DomainStart, curve.DomainEnd)) is not { } exact ||
                    BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial ||
                    !chart.CreateIsoCurveAtV(rowStation).Extract(span).FitsAlignedCurve(increases ? spatial : spatial.Reverse(), Tolerance))
                    return false;
                curvedTrim = increases ? exact : exact.Reverse();
            }
            row.Add(new(use.Edge, span, increases ? start : end, increases ? end : start, cap.Face, capLoop, cap.TrimIndex,
                increases != capTrim.IsReversed, plane, curvedTrim));
        }
        if (near is not { } id || near != far || !IsContinuous(lower) || !IsContinuous(upper))
            return false;
        seam = id;
        return true;

        bool IsContinuous(List<CylindricalSeamArc> row)
        {
            row.Sort((a, b) => a.Range.Min.CompareTo(b.Range.Min));
            if (row.Count == 0 || row[0].Start != row[^1].End ||
                !NearU(row[0].Range.Min, bounds.U.Min) || !NearU(row[^1].Range.Max, bounds.U.Max))
                return false;
            for (var i = 1; i < row.Count; i++)
                if (row[i - 1].End != row[i].Start || !NearU(row[i - 1].Range.Max, row[i].Range.Min))
                    return false;
            return true;
        }

        (double U, double V) Uv(Point3d point) => swapped ? (point.Y, point.X) : (point.X, point.Y);
        bool NearU(double a, double b) => Math.Abs(a - b) <= uResolution;
        bool NearV(double a, double b) => Math.Abs(a - b) <= vResolution;
    }

    private static BSplineCurve CarryCylinderRimTrim(ParameterInterval range, ParameterInterval span, CylindricalSeamArc first,
        CylindricalSeamArc? second, double period, Bounds2d neighborDomain)
    {
        var a = ReadPiece(first, 0);
        var b = second is { } next ? ReadPiece(next, period) : null;
        if (a is null || b is null)
            return a ?? b ?? throw new NotSupportedException("The restarted rim has no trim in the neighboring chart.");
        var endpointGap = a.Evaluate(a.DomainEnd).OffsetFrom(b.Evaluate(b.DomainStart)).Length;
        if (endpointGap > FaceUvRegion.ReadResolution(neighborDomain) ||
            BSplineCurve.Join([new(a), new(b)]) is not { } joined)
            throw new NotSupportedException("The adjacent rim trims cannot be joined in their existing chart.");
        return joined.Reparameterize(span);

        BSplineCurve? ReadPiece(CylindricalSeamArc arc, double shift)
        {
            var low = Math.Max(range.Min, arc.Range.Min + shift);
            var high = Math.Min(range.Max, arc.Range.Max + shift);
            if (!(low < high))
                return null;
            var source = arc.CurvedTrim ?? throw new NotSupportedException("The neighboring face needs an exact rim trim.");
            var sourceRange = new ParameterInterval(source.DomainStart, source.DomainEnd);
            var p = sourceRange.Evaluate(Math.Clamp((low - shift - arc.Range.Min) / arc.Range.Length, 0, 1));
            var q = sourceRange.Evaluate(Math.Clamp((high - shift - arc.Range.Min) / arc.Range.Length, 0, 1));
            var from = low == range.Min ? span.Min : span.Min + (low - range.Min);
            var to = high == range.Max ? span.Max : span.Min + (high - range.Min);
            return source.Extract(new(p, q)).Reparameterize(new(from, to));
        }
    }

    private bool CanMergeOldRimBreak(CylindricalSeamArc last, CylindricalSeamArc first, BrepEdgeId seam)
    {
        var a = GetEdge(last.Edge);
        var b = GetEdge(first.Edge);
        if (last.CapLoop != first.CapLoop || last.CapForward != first.CapForward ||
            a.MassAttribute != b.MassAttribute || !Equals(a.CurveLabel, b.CurveLabel) ||
            !CanRemoveOldRimVertex(last.End, seam, last.Edge, first.Edge))
            return false;
        var count = GetLoop(last.CapLoop).TrimCount;
        return last.CapForward ? (last.CapIndex + 1) % count == first.CapIndex :
            (first.CapIndex + 1) % count == last.CapIndex;
    }

    private bool CanRemoveOldRimVertex(BrepVertexId vertex, BrepEdgeId seam, BrepEdgeId first, BrepEdgeId second)
    {
        if (GetVertex(vertex).MassAttribute.HasValue)
            return false;
        for (var i = 0; i < _edges.Length; i++)
            if (i != seam.Index && i != first.Index && i != second.Index &&
                (_edges[i].StartVertex == vertex || _edges[i].EndVertex == vertex))
                return false;
        return true;
    }

    private readonly record struct CylindricalSeamArc(BrepEdgeId Edge, ParameterInterval Range, BrepVertexId Start, BrepVertexId End,
        BrepFaceId CapFace, BrepLoopId CapLoop, int CapIndex, bool CapForward, PlanarSurface3d? Plane, BSplineCurve? CurvedTrim);
}
