// Adapts closed spline bands in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private ISurface3d ReadFaceSupport(ulong id, double tolerance)
    {
        var surface = ReadSurface(id);
        if (surface is not BSplineSurface spline)
            return surface;
        spline = spline.RepairPeriodicBoundary(tolerance);
        var domain = new Bounds2d(spline.DomainU.Start, spline.DomainV.Start, spline.DomainU.End, spline.DomainV.End);
        if (spline.KnotsU[0] == domain.Min.X && spline.KnotsU[^1] == domain.Max.X &&
            spline.KnotsV[0] == domain.Min.Y && spline.KnotsV[^1] == domain.Max.Y)
            return spline;

        var definition = ReadData(() => _geometryRecords.ReadSplineSurface(id));
        // Clamp an authored periodic face support without changing the seam parameters.
        var declaresClosure = definition.ClosedU == StepLogical.True || definition.ClosedV == StepLogical.True;
        return declaresClosure ? spline.Extract(domain) : spline;
    }

    private StepFaceSeam? PrepareSplineSeam(ulong faceId, ulong supportId, BSplineSurface spline,
        StepFaceBounds bounds, StepFaceTopology topology)
    {
        if (bounds.Edges.Count is < 1 or > 2 || (bounds.Edges.Count == 2 && bounds.Vertices.Count != 0))
            return null;
        var support = new PeriodicSplineSurface3d(spline);
        if (!support.IsPeriodicU && !support.IsPeriodicV)
            return null;
        var tolerance = GetFaceTolerance(faceId);
        if (support.IsPeriodicU && support.IsPeriodicV)
            return PrepareDoublyClosedSplineBand(faceId, supportId, spline, support, bounds, topology, tolerance);
        var axis = support.IsPeriodicU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var seam = support.IsPeriodicU ? support.DomainU : support.DomainV;
        if (!TryReadSplineRim(faceId, bounds.Edges[0], topology, supportId, support, tolerance, out var first))
            return PrepareFittedSplineBand(supportId, spline, support, bounds, topology, tolerance);

        var turnA = Winding(first, axis);
        var slack = 1e-7 * seam.Length;
        if (Math.Abs(Math.Abs(turnA) - seam.Length) > slack)
            return PrepareFittedSplineBand(supportId, spline, support, bounds, topology, tolerance);
        if (bounds.Edges.Count == 1)
            return PrepareSplineCap(faceId, spline, bounds, first, axis, seam,
                support.IsPeriodicU ? support.DomainV : support.DomainU, turnA > 0, topology, tolerance);
        if (!TryReadSplineRim(faceId, bounds.Edges[1], topology, supportId, support, tolerance, out var second) ||
            Math.Abs(turnA + Winding(second, axis)) > slack)
            return PrepareFittedSplineBand(supportId, spline, support, bounds, topology, tolerance);

        var a = FindSplineBandHit(first, axis, seam, topology, tolerance);
        var b = FindSplineBandHit(second, axis, seam, topology, tolerance);
        if (a is null || b is null)
            return PrepareFittedSplineBand(supportId, spline, support, bounds, topology, tolerance) ??
                throw new StepGeometryException(faceId, "Each winding spline rim must meet the support seam at a unique point.");
        // solidcore-step/src/assembly/seams.rs::seam_start keeps an existing vertex
        // before looking for a crossing. A crossing within tolerance of an end cannot
        // become a split. The anchored fit certifies both original closed rim ends.
        if (IsShortInteriorSplit(a.Value) && IsShortInteriorSplit(b.Value) &&
            PrepareFittedSplineBand(supportId, spline, support, bounds, topology, tolerance) is { } anchored)
            return anchored;

        return (turnA > 0) == support.IsPeriodicU ? new StepBandSeam(0, 1, a.Value, b.Value, axis) :
            new StepBandSeam(1, 0, b.Value, a.Value, axis);

        bool IsShortInteriorSplit(StepBandHit hit)
        {
            var edge = topology.Modeled[hit.Edge];
            var interval = edge.Interval;
            if (!(interval.Min < hit.Parameter && hit.Parameter < interval.Max))
                return false;

            var point = At(hit, topology);
            return point.OffsetFrom(edge.Curve.Evaluate(interval.Min)).Length <= tolerance ||
                point.OffsetFrom(edge.Curve.Evaluate(interval.Max)).Length <= tolerance;
        }
    }

    private StepBandSeam? PrepareDoublyClosedSplineBand(ulong faceId, ulong supportId, BSplineSurface spline,
        PeriodicSplineSurface3d support, StepFaceBounds bounds, StepFaceTopology topology, double tolerance)
    {
        if (bounds.Edges.Count != 2 || bounds.Edges[0] is not [var first] || bounds.Edges[1] is not [var second] ||
            first.Edge == second.Edge || spline.Weights.IsEmpty || spline.ControlPointCountU > 32 || spline.ControlPointCountV > 32 ||
            !IsBareCircularRim(first) || !IsBareCircularRim(second))
            return null;

        var limit = Math.Min(tolerance, Brep.DefaultTolerance) / 4;
        var a = ReadRims(first);
        var b = ReadRims(second);
        if (a.Count == 0 || b.Count == 0)
            return null;
        var axis = a[0].Axis;
        if (b[0].Axis != axis || a.Any(rim => rim.Axis != axis) || b.Any(rim => rim.Axis != axis))
            throw new StepGeometryException(faceId, "The spline band bounds wind in different spline parameters.");

        var windU = axis == SurfaceParameterAxis.U;
        var wrap = windU ? support.DomainU : support.DomainV;
        var transverse = windU ? support.DomainV : support.DomainU;
        if (!IsUniqueRim(a, transverse) || !IsUniqueRim(b, transverse) || a[0].Rim.IsIncreasing == b[0].Rim.IsIncreasing ||
            topology.StartVertex(first) == topology.StartVertex(second))
            throw new StepGeometryException(faceId, "The spline band needs two distinct opposite one-turn rims.");

        // In the natural chart, material lies to the left of each directed rim. An endpoint
        // on the other periodic axis can appear at either knot end. Use the directed pair to
        // select its address, so identical rims cannot select the opposite side of the torus.
        var lowerLoop = a[0].Rim.IsIncreasing == windU ? 0 : 1;
        var (lowRims, highRims) = lowerLoop == 0 ? (a, b) : (b, a);
        StepBandSeam? band = null;
        foreach (var low in lowRims)
        foreach (var high in highRims)
        {
            var from = low.Rim.Transverse.Min;
            var to = high.Rim.Transverse.Min;
            if (!(from < to && to - from < transverse.Length))
                continue;
            var across = new ParameterInterval(from, to);
            var near = MakeIso(windU, wrap.Min, across);
            var far = MakeIso(windU, wrap.Max, across);
            if (!(near.Evaluate(from).OffsetFrom(near.Evaluate(to)).Length > tolerance) ||
                !HasRimCorrespondence(new(near, across), far, limit))
                continue;
            if (band is not null)
                throw new StepGeometryException(faceId, "The two winding spline rims do not select a unique band.");
            var lowHit = new StepBandHit(low.Rim.Loop.Trims[0].Edge!.Value, low.Rim.Interval.Min);
            var highHit = new StepBandHit(high.Rim.Loop.Trims[0].Edge!.Value, high.Rim.Interval.Min);
            band = new(lowerLoop, 1 - lowerLoop, lowHit, highHit, axis) { FittedRims = new(low.Rim, high.Rim) };
        }
        return band ?? throw new StepGeometryException(faceId, "The winding spline rims do not bound a band at the support seam.");

        bool IsBareCircularRim(FaceBoundaryUse use)
        {
            var edge = topology.Edges[use.Edge];
            return edge.CurveLabel is CircleRecord && edge.StartVertex is not null && edge.StartVertex == edge.EndVertex &&
                use.SourceEdge is { } sourceEdge && !ReadAuthoredSplineTrims(sourceEdge, supportId).Any();
        }

        List<(SurfaceParameterAxis Axis, StepFittedSplineRim Rim)> ReadRims(FaceBoundaryUse use)
        {
            var result = new List<(SurfaceParameterAxis, StepFittedSplineRim)>();
            var spatial = topology.Modeled[use.Edge];
            var range = spatial.Interval;
            if (!range.HasSameBounds(spatial.Curve.DomainStart, spatial.Curve.DomainEnd))
                return result;
            var vertex = new RoundedVector3d(CoordinateConversion.Read(topology.Vertex(topology.StartVertex(use)).Point));
            AddIsoRims(SurfaceParameterAxis.U, support.DomainU, spline.KnotsV);
            AddIsoRims(SurfaceParameterAxis.V, support.DomainV, spline.KnotsU);
            return result;

            void AddIsoRims(SurfaceParameterAxis along, ParameterInterval winding, ReadOnlySpan<double> cuts)
            {
                var alongU = along == SurfaceParameterAxis.U;
                var previous = double.NegativeInfinity;
                foreach (var cut in cuts)
                {
                    if (cut == previous)
                        continue;
                    previous = cut;
                    var start = alongU ? new Point2d(winding.Min, cut) : new Point2d(cut, winding.Min);
                    var end = alongU ? new Point2d(winding.Max, cut) : new Point2d(cut, winding.Max);
                    if (!NearVertex(start) || !NearVertex(end))
                        continue;

                    // A full isocurve in the original model-edge parameters proves a single
                    // winding, including the sided points at both seam ends. Fit no samples here.
                    var forward = MakeIso(!alongU, cut, winding).Reparameterize(range);
                    var increasing = HasRimCorrespondence(spatial, forward, limit);
                    var decreasing = HasRimCorrespondence(spatial, forward.Reverse().Reparameterize(range), limit);
                    if (increasing == decreasing)
                        continue;
                    var guide = new BSplineCurve2d(1, increasing ? [start, end] : [end, start],
                        [range.Min, range.Min, range.Max, range.Max]);
                    var loop = new LoopRecord([new(use.Edge, null, use.IsReversed, UvCurveConverter.ToRecord(guide))]);
                    result.Add((along, new(loop, range, new(cut, cut), increasing != use.IsReversed)));
                }
            }

            bool NearVertex(Point2d uv) =>
                (new RoundedVector3d(spline.Evaluate(uv.X, uv.Y)) - vertex).ScaledLength().High <= limit;
        }

        BSplineCurve MakeIso(bool fixedU, double at, ParameterInterval range) =>
            fixedU ? spline.CreateIsoCurveAtU(at, range) : spline.CreateIsoCurveAtV(at, range);

        static bool IsUniqueRim(List<(SurfaceParameterAxis Axis, StepFittedSplineRim Rim)> rims, ParameterInterval transverse) =>
            rims.Count == 1 || rims.Count == 2 && rims[0].Rim.Transverse.Min == transverse.Min &&
                rims[1].Rim.Transverse.Min == transverse.Max && rims[0].Rim.IsIncreasing == rims[1].Rim.IsIncreasing;
    }

    private StepBandSeam? PrepareFittedSplineBand(ulong supportId, BSplineSurface spline, PeriodicSplineSurface3d support,
        StepFaceBounds bounds, StepFaceTopology topology, double tolerance)
    {
        if (!support.IsPeriodicU || support.IsPeriodicV || supportId == 0 || bounds.Edges.Count != 2 ||
            bounds.Edges[0] is not [var first] || bounds.Edges[1] is not [var second] || first.Edge == second.Edge ||
            !spline.Weights.IsEmpty || spline.ControlPointCountU > 256 || spline.ControlPointCountV > 256)
            return null;

        // The source's cubic U basis is periodic before extraction. Its last three rows repeat its first three.
        var entity = RequireEntity(supportId);
        if (entity.Name != "B_SPLINE_SURFACE_WITH_KNOTS" && entity.FindRecord("B_SPLINE_SURFACE") is null)
            return null;
        var authored = ReadData(() => _geometryRecords.ReadSplineSurface(supportId));
        const int degree = 3;
        var repeated = degree * authored.CountV;
        if (authored.ClosedU != StepLogical.True || authored.ClosedV != StepLogical.False || authored.DegreeU != degree ||
            authored.CountU <= 2 * degree || !authored.Weights.IsEmpty ||
            authored.KnotsU.Multiplicities.Any(multiplicity => multiplicity != 1) ||
            !HasUniformKnots(authored.KnotsU.Values.AsSpan()) ||
            !authored.ControlPoints.AsSpan()[..repeated].SequenceEqual(authored.ControlPoints.AsSpan()[^repeated..]))
            return null;

        // The two separately clamped end rows can differ by extraction roundoff. Their shared V basis bounds
        // both actual seam lifts by the largest corresponding control gap over the entire isocurve.
        var countV = spline.ControlPointCountV;
        for (var i = 0; i < countV; i++)
        {
            var low = new RoundedVector3d(spline.ControlPoints[i]);
            var high = new RoundedVector3d(spline.ControlPoints[spline.ControlPoints.Length - countV + i]);
            if (!((low - high).ScaledLength().High <= Math.Min(tolerance, Brep.DefaultTolerance) / 3))
                return null;
        }

        if (!TryFollowFittedSplineRim(first, supportId, support, topology, tolerance, out var a) ||
            !TryFollowFittedSplineRim(second, supportId, support, topology, tolerance, out var b) ||
            a.IsIncreasing == b.IsIncreasing)
            return null;
        var (lower, upper) = a.IsIncreasing ? (a, b) : (b, a);
        if (!(lower.Transverse.Max < upper.Transverse.Min))
            return null;
        var lowLoop = a.IsIncreasing ? 0 : 1;
        var lowHit = new StepBandHit(lower.Loop.Trims[0].Edge!.Value, lower.Interval.Min);
        var highHit = new StepBandHit(upper.Loop.Trims[0].Edge!.Value, upper.Interval.Min);
        if (topology.Edges[lowHit.Edge].StartVertex == topology.Edges[highHit.Edge].StartVertex)
            return null;
        return new(lowLoop, 1 - lowLoop, lowHit, highHit, SurfaceParameterAxis.U) { FittedRims = new(lower, upper) };
    }

    private bool TryFollowFittedSplineRim(FaceBoundaryUse use, ulong supportId, PeriodicSplineSurface3d support,
        StepFaceTopology topology, double tolerance, out StepFittedSplineRim rim)
    {
        rim = default;
        if (use.SourceEdge is not { } sourceId || ReadAuthoredSplineTrims(sourceId, supportId).Any())
            return false;
        var authored = ReadEdge(sourceId);
        var edge = topology.Modeled[use.Edge];
        var definition = topology.Edges[use.Edge];
        var range = edge.Interval;
        if (authored.Start.Id != authored.End.Id || definition.StartVertex is not { } vertex || definition.EndVertex != vertex ||
            range.Min != edge.Curve.DomainStart || range.Max != edge.Curve.DomainEnd || !HasClosedOrbit())
            return false;

        var u = support.DomainU;
        var v = support.DomainV;
        var seam = new Bounds2d(u.Min, v.Min, u.Min, v.Max);
        if (!SurfaceParameterCurves.TryReadFittedSplineTrimAnchor(support, edge, seam, range.Min, tolerance, out var low))
            return false;
        var high = new Point2d(u.Max, low.Y);
        var chart = low.Y == v.Min || low.Y == v.Max ? new Bounds2d(u.Min, low.Y, u.Max, low.Y) : new Bounds2d(u, v);
        // Test both candidate continuations from the real seam vertex. Only one direction may cover a complete orbit.
        var increasing = Follow(low, high, increasing: true, out var forward, out var forwardGap, out var forwardV);
        var decreasing = Follow(high, low, increasing: false, out var backward, out var backwardGap, out var backwardV);
        if (increasing == decreasing)
            return false;
        var (curve, gap, transverse) = increasing ? (forward!, forwardGap, forwardV) : (backward!, backwardGap, backwardV);
        var reach = double.BitIncrement(3 * gap);
        if (!HasFittedRimChord(edge, authored.Start.Point, reach))
            return false;

        var loop = new LoopRecord([new(use.Edge, null, use.IsReversed, UvCurveConverter.ToRecord(curve))]);
        rim = new(loop, range, transverse, increasing != use.IsReversed);
        return true;

        bool HasClosedOrbit() => edge.Curve switch
        {
            // The STEP edge reader already verified the conic label and built four exact quarter arcs.
            HomogeneousBSplineCurve { Degree: 2 } circle =>
                definition.CurveLabel is CircleRecord && authored.Curve is Circle3d && authored.Interval.Length == Math.Tau &&
                range.Length == 4 && circle.ControlPoints.Length == 9,
            BSplineCurve { Degree: 3 } cubic => cubic.Weights.IsEmpty && cubic.ControlPoints.Length is > 6 and <= 256 &&
                HasUniformKnots(cubic.Knots) && cubic.ControlPoints[..3].SequenceEqual(cubic.ControlPoints[^3..]),
            _ => false,
        };

        bool Follow(Point2d from, Point2d to, bool increasing, out BSplineCurve2d? curve, out double gap,
            out ParameterInterval transverse)
        {
            transverse = ParameterInterval.Empty;
            if (!SurfaceParameterCurves.TryFollowFittedSplineTrim(support, edge, chart, from, to, backward: false,
                    tolerance, out curve, out gap))
                return false;
            var controls = curve.ControlPoints;
            var knots = curve.Knots;
            if (controls[0] != from || controls[^1] != to)
                return false;
            for (var i = 0; i < controls.Length; i++)
            {
                if (i > 0 && (increasing ? controls[i].X < controls[i - 1].X : controls[i].X > controls[i - 1].X))
                    return false;
                transverse = transverse.Include(controls[i].Y);
            }
            // A nonzero knot span must cover an increasing or decreasing interval, including next to either seam side.
            for (var i = curve.Degree; i < controls.Length; i++)
                if (knots[i] < knots[i + 1] && controls[i - curve.Degree].X == controls[i].X)
                    return false;
            return true;
        }
    }

    private static bool HasUniformKnots(ReadOnlySpan<double> knots)
    {
        if (knots.Length < 2)
            return false;
        var step = knots[1] - knots[0];
        if (!(step > 0 && double.IsFinite(step)))
            return false;
        for (var i = 2; i < knots.Length; i++)
            if (knots[i] - knots[i - 1] != step)
                return false;
        return true;
    }

    private static bool HasFittedRimChord(SurfaceBoundaryEdge edge, Point3d origin, double reach)
    {
        if (!double.IsFinite(reach))
            return false;
        var range = edge.Interval;
        var spans = CurveTaylorSpan.Read(edge.Curve, range, origin, continuity: 0);
        var start = spans.FirstOrDefault(span => span.Domain.Contains(range.Min));
        var middle = spans.FirstOrDefault(span => span.Domain.Contains(range.Midpoint));
        if (start is null || middle is null || !start.TryReadPoint(range.Min, range.Min, out var a) ||
            !middle.TryReadPoint(range.Midpoint, range.Midpoint, out var b))
            return false;
        var offset = a - b;
        var chordLower = new RoundedVector3d(offset.X, offset.Y, offset.Z).ScaledLength().Low;
        // The two points are on the same stored rim. A local gap cannot consume a significant part of that model chord.
        return chordLower > 0 && reach <= double.BitDecrement(chordLower / 8);
    }

    private bool TryReadSplineRim(ulong faceId, FaceBoundaryUse[] boundary, StepFaceTopology topology, ulong supportId,
        PeriodicSplineSurface3d support, double tolerance, [NotNullWhen(true)] out LoopRecord? rim)
    {
        var uses = ReadSplineLoopUses(faceId, boundary, topology, supportId, support, tolerance, out _);
        return BrepConverter.TryRecoverFittedParameterLoop(support.Spline, topology.Edges, uses, out rim, tolerance);
    }

    private static double Winding(LoopRecord ring, SurfaceParameterAxis axis) =>
        ring.Trims.Sum(trim => Along(TrimEnd(trim, start: false), axis) - Along(TrimEnd(trim, start: true), axis));

    private static StepBandHit? FindSplineBandHit(LoopRecord ring, SurfaceParameterAxis axis, ParameterInterval seam,
        StepFaceTopology topology, double tolerance)
    {
        StepBandHit? hit = null;
        var epsilon = 1e-10 * seam.Length;
        foreach (var trim in ring.Trims)
        {
            var edge = trim.Edge!.Value;
            var curve = UvCurveConverter.ReadCurve((UvCurveRecord)trim.ParameterCurve);
            var knots = curve is BSplineCurve2d spline ? spline.Knots : ((HomogeneousBSplineCurve2d)curve).Knots;
            for (var i = 1; i < knots.Length; i++)
            {
                var start = Math.Max(knots[i - 1], curve.DomainStart);
                var end = Math.Min(knots[i], curve.DomainEnd);
                if (!(start < end))
                    continue;
                var interval = new ParameterInterval(start, end);
                var from = start;
                var a = Along(curve.Evaluate(from), axis);
                const int intervalsPerSpan = 16;
                for (var j = 1; j <= intervalsPerSpan; j++)
                {
                    var to = interval.Evaluate(j / (double)intervalsPerSpan);
                    var b = Along(curve.Evaluate(to, j == intervalsPerSpan ? SplineKnotSide.Left : SplineKnotSide.Right), axis);
                    var middle = a * .5 + b * .5;
                    var target = seam.Min + Math.Round((middle - seam.Min) / seam.Length) * seam.Length;
                    if (Math.Abs(a - target) <= epsilon && !Include(edge, from) ||
                        Math.Abs(b - target) <= epsilon && !Include(edge, to))
                        return null;
                    if (Math.Abs(a - target) > epsilon && Math.Abs(b - target) > epsilon &&
                        (a < target) != (b < target) && !Include(edge, FindRoot(from, to, a < b)))
                        return null;
                    (from, a) = (to, b);

                    double FindRoot(double low, double high, bool rising)
                    {
                        for (var iteration = 0; iteration < 56; iteration++)
                        {
                            var t = low * .5 + high * .5;
                            if (t == low || t == high)
                                break;
                            if ((Along(curve.Evaluate(t), axis) < target) == rising)
                                low = t;
                            else
                                high = t;
                        }
                        return low * .5 + high * .5;
                    }
                }
            }
        }
        return hit;

        bool Include(int edge, double parameter)
        {
            var candidate = new StepBandHit(edge, parameter);
            if (hit is { } prior && At(prior, topology).OffsetFrom(At(candidate, topology)).Length > tolerance)
                return false;
            var range = topology.Modeled[edge].Interval;
            if (hit is null || parameter == range.Min || parameter == range.Max)
                hit = candidate;
            return true;
        }
    }

    private FaceRecord AppendSplineBand(PreparedStepFace face, BSplineSurface spline, StepFaceBounds bounds, StepBandSeam band,
        StepFaceTopology topology, List<LoopRecord> loops)
    {
        var tolerance = GetFaceTolerance(face.Id);
        var support = new PeriodicSplineSurface3d(spline);
        var alongU = band.Axis == SurfaceParameterAxis.U;
        var wrap = alongU ? support.DomainU : support.DomainV;
        var crossAxis = alongU ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var crossDomain = alongU ? support.DomainV : support.DomainU;
        var lowerVertex = topology.SeamVertex(band.Lower);
        var upperVertex = topology.SeamVertex(band.Upper);
        var fitted = band.FittedRims;
        if (fitted is not null &&
            (!MatchesFittedRim(band.LowerLoop, fitted.Lower) || !MatchesFittedRim(band.UpperLoop, fitted.Upper)))
            throw new StepGeometryException(face.Id, "An anchored fitted spline rim changed during shared edge partitioning.");
        var lower = fitted?.Lower.Loop ?? ReadSplineRimAtSeam(face, bounds.Edges[band.LowerLoop], lowerVertex, topology, support, tolerance);
        var upper = fitted?.Upper.Loop ?? ReadSplineRimAtSeam(face, bounds.Edges[band.UpperLoop], upperVertex, topology, support, tolerance);
        var from = Math.Clamp(Along(TrimEnd(lower.Trims[0], start: true), crossAxis), crossDomain.Min, crossDomain.Max);
        var to = Math.Clamp(Along(TrimEnd(upper.Trims[0], start: true), crossAxis), crossDomain.Min, crossDomain.Max);
        if (!(from < to))
            throw new StepGeometryException(face.Id, "The winding boundaries do not bound a spline band in natural chart order.");
        var loop = CloseBandLoop(face.Id, spline, band.Axis, wrap, new(from, to), lower, upper, lowerVertex, upperVertex,
            tolerance, topology, loops);
        if (fitted is not null)
        {
            topology.CoverFittedSplineRim(face.Id, spline, band.Lower.Edge, fitted.Lower, tolerance);
            topology.CoverFittedSplineRim(face.Id, spline, band.Upper.Edge, fitted.Upper, tolerance);
        }
        return new(SurfaceConverter.WriteSpline(spline), [loop], face.Reversed, null);

        bool MatchesFittedRim(int loopIndex, StepFittedSplineRim rim) =>
            bounds.Edges[loopIndex] is [var use] && rim.Loop.Trims[0].Edge == use.Edge &&
            rim.Loop.Trims[0].IsReversed == use.IsReversed && topology.Modeled[use.Edge].Interval == rim.Interval;
    }

    private LoopRecord ReadSplineRimAtSeam(PreparedStepFace face, FaceBoundaryUse[] rim, int vertex,
        StepFaceTopology topology, PeriodicSplineSurface3d support, double tolerance)
    {
        var boundary = RotateToVertex(face.Id, rim, vertex, topology);
        return TryReadSplineRim(face.Id, boundary, topology, face.SupportId, support, tolerance, out var ring)
            ? ring : throw new StepGeometryException(face.Id, "The winding rim cannot be lifted onto its spline support.");
    }

    private static double Along(Point2d point, SurfaceParameterAxis axis) => axis == SurfaceParameterAxis.U ? point.X : point.Y;

    private readonly record struct StepFittedSplineRim(LoopRecord Loop, ParameterInterval Interval,
        ParameterInterval Transverse, bool IsIncreasing);

    private sealed partial class StepFaceTopology
    {
        internal void CoverFittedSplineRim(ulong face, BSplineSurface spline, int edge, StepFittedSplineRim rim, double tolerance)
        {
            // A small fit residual at the stations does not rule out an intervening excursion.
            var reach = MeasureFittedSplineEdgeTolerance(spline, rim.Loop.Trims[0], edge, tolerance,
                periodic: new PeriodicSplineSurface3d(spline));
            if (!(reach.Tolerance <= MaximumImportTolerance))
                throw new StepGeometryException(face, "A fitted rim lies off the face beyond the allowed edge tolerance.");
            CoverSplineGap(edge, reach);
        }
    }
}
