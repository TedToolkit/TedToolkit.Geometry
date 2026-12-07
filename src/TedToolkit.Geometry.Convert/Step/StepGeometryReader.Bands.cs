// Adapts winding, band_seam and join_by_seam in SolidCore's solidcore-step/src/assembly/seams.rs. See NOTICE.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private StepFaceSeam? PrepareSeam(ulong id, ulong supportId, ISurface3d surface, StepFaceBounds bounds,
        StepFaceTopology topology, IReadOnlySet<int>? polarLoops = null)
    {
        if (surface is BSplineSurface spline)
            return PrepareSplineSeam(id, supportId, spline, bounds, topology);
        if (bounds.Edges.Count == 0)
            return null;
        if (surface is ToroidalSurface3d axisCrossing && Math.Abs(axisCrossing.MajorRadius) <= axisCrossing.MinorRadius)
            return PrepareToroidalSeam(id, axisCrossing, bounds, topology, GetFaceTolerance(id));
        if (surface is TorusSurface3d torus && bounds.Edges.Count >= 2)
        {
            var tolerance = GetFaceTolerance(id);
            return PrepareAnalyticBand(id, bounds, new(torus.Frame), topology, tolerance) ??
                PrepareAnalyticBand(id, bounds, new(torus.Frame, torus), topology, tolerance);
        }
        if (AxialFrame(surface) is not { } frame)
            return null;
        var reach = GetFaceTolerance(id);
        var ruled = surface is CylinderSurface3d or ConeSurface3d ? AnalyticLabel(id, surface) : null;
        var band = bounds.Edges.Count >= 2 ? PrepareAnalyticBand(id, bounds, new(frame), topology, reach, ruled, polarLoops) : null;
        if (band is not null)
            return band;
        return surface is ConeSurface3d or SphereSurface3d or PlacedRevolutionSurface3d
            ? PrepareAnalyticCap(id, AnalyticLabel(id, surface), bounds, frame, topology, reach, polarLoops) : null;
    }

    private static StepBandSeam? PrepareAnalyticBand(ulong id, StepFaceBounds bounds, BandCoordinates chart, StepFaceTopology topology,
        double tolerance, IBrepFaceLabel? ruled = null, IReadOnlySet<int>? polarLoops = null)
    {
        if (chart.Axis == SurfaceParameterAxis.V && (bounds.Edges.Count is < 2 or > 3 || bounds.Vertices.Count != 0))
            return null;
        var lowerDirection = chart.Axis == SurfaceParameterAxis.U ? 1 : -1;
        var lowerLoop = -1;
        var upperLoop = -1;
        StepBandTrace? lower = null, upper = null;
        for (var i = 0; i < bounds.Edges.Count; i++)
        {
            if (polarLoops?.Contains(i) == true)
                continue;
            var trace = TraceBandLoop(bounds.Edges[i], chart, topology, tolerance);
            if (trace?.Direction == lowerDirection)
            {
                if (lower is not null)
                    return null;
                (lowerLoop, lower) = (i, trace);
            }
            if (trace?.Direction == -lowerDirection)
            {
                if (upper is not null)
                    return null;
                (upperLoop, upper) = (i, trace);
            }
        }
        if (lower is null || upper is null)
            return null;
        if (ruled is not null && (IsWoundRim(ruled, bounds.Edges[lowerLoop], topology, tolerance) ||
                IsWoundRim(ruled, bounds.Edges[upperLoop], topology, tolerance)))
            return PrepareWoundBand(id, bounds, chart.Frame, lowerLoop, upperLoop, topology, tolerance);
        var clearance = chart.Axis == SurfaceParameterAxis.U
            ? ReadSeamClearance(bounds, chart.Frame, topology, tolerance, lowerLoop, upperLoop) : null;

        foreach (var a in lower.Vertices.Take(100))
        foreach (var b in upper.Vertices.Take(100))
        {
            var radius = Math.Max(a.Radius, b.Radius);
            if (Math.Abs(AngleDifference(a.Angle, b.Angle)) * radius <= tolerance &&
                Clear(a.Angle) && Clear(b.Angle) &&
                a.Point.OffsetFrom(b.Point).Length > tolerance &&
                TryFindBandHit(lower, a.Angle, chart, topology, tolerance, out _) &&
                TryFindBandHit(upper, a.Angle, chart, topology, tolerance, out _))
                return new(lowerLoop, upperLoop, a.Hit, b.Hit, chart.Axis)
                {
                    CanSeatCylinderRims = ruled is CylinderFaceLabel && bounds.Edges.Count == 2 && bounds.Vertices.Count == 0,
                };
        }
        foreach (var a in lower.Vertices.Take(100))
            if (Clear(a.Angle) && TryFindBandHit(lower, a.Angle, chart, topology, tolerance, out _) &&
                TryFindBandHit(upper, a.Angle, chart, topology, tolerance, out var hit) &&
                a.Point.OffsetFrom(At(hit, topology)).Length > tolerance)
                return new(lowerLoop, upperLoop, a.Hit, hit, chart.Axis);
        foreach (var b in upper.Vertices.Take(100))
            if (Clear(b.Angle) && TryFindBandHit(upper, b.Angle, chart, topology, tolerance, out _) &&
                TryFindBandHit(lower, b.Angle, chart, topology, tolerance, out var hit) &&
                b.Point.OffsetFrom(At(hit, topology)).Length > tolerance)
                return new(lowerLoop, upperLoop, hit, b.Hit, chart.Axis);
        if (clearance?.WidestClear() is { } angle &&
            TryFindBandHit(lower, angle, chart, topology, tolerance, out var low) &&
            TryFindBandHit(upper, angle, chart, topology, tolerance, out var high) &&
            At(low, topology).OffsetFrom(At(high, topology)).Length > tolerance)
            return new(lowerLoop, upperLoop, low, high, chart.Axis);
        throw new StepGeometryException(id, "The winding boundaries have no clear seam with a unique intersection on each rim.");

        bool Clear(double angle) => clearance is null || clearance.IsClear(angle);
    }

    private static StepBandTrace? TraceBandLoop(FaceBoundaryUse[] loop, BandCoordinates chart, StepFaceTopology topology, double tolerance)
    {
        const int segments = 16;
        var vertices = new StepBandVertex[loop.Length];
        var spans = new List<StepBandSpan>();
        var angle = 0d;
        for (var i = 0; i < loop.Length; i++)
        {
            var use = loop[i];
            var edge = topology.Modeled[use.Edge];
            var previous = default(StepBandSample);
            for (var j = 0; j <= segments; j++)
            {
                var fraction = j / (double)segments;
                var t = edge.Interval.Evaluate(use.IsReversed ? 1 - fraction : fraction);
                var point = edge.Curve.Evaluate(t, use.IsReversed ? SplineKnotSide.Left : SplineKnotSide.Right);
                var (raw, radius) = chart.Read(point);
                if (!(radius > tolerance))
                    return null;
                angle = i == 0 && j == 0 ? raw : angle + AngleDifference(raw, angle);
                var current = new StepBandSample(t, angle);
                if (j == 0)
                    vertices[i] = new(new(use.Edge, t), angle, radius, point);
                else
                    spans.Add(new(use.Edge, previous, current));
                previous = current;
            }
        }
        var turn = angle - vertices[0].Angle;
        return Math.Abs(Math.Abs(turn) - Math.Tau) <= 1e-7 ? new(Math.Sign(turn), vertices, spans) : null;
    }

    private static StepPole? InferWindingPole(IBrepFaceLabel label, StepBandTrace trace, Frame3d axis, double tolerance)
    {
        if (label is RevolutionFaceLabel { Revolution: var revolution })
        {
            var domain = revolution.ProfileDomain;
            return RevolutionPole(revolution, trace.Direction > 0 ? domain.Max : domain.Min, tolerance);
        }
        if (label is SphereFaceLabel ball)
            return new(axis.Origin.Along(axis.ZAxis, trace.Direction * ball.Radius), trace.Direction * Math.PI / 2);
        var coneLabel = (ConeFaceLabel)label;
        if (coneLabel.HalfAngleRadians == 0)
            return null;
        var height = -coneLabel.RadiusAtOrigin / Math.Tan(coneLabel.HalfAngleRadians);
        var point = axis.Origin.Along(axis.ZAxis, height);
        var rimHeight = axis.ToLocal(trace.Vertices[0].Point).Z;
        return point.IsFinite && (height - rimHeight) * trace.Direction > tolerance ? new(point, height) : null;
    }

    private static bool TryFindBandHit(StepBandTrace trace, double angle, BandCoordinates chart, StepFaceTopology topology,
        double tolerance, out StepBandHit hit)
    {
        hit = default;
        var found = false;
        foreach (var span in trace.Spans)
        {
            var near = (span.Start.Angle + span.End.Angle) / 2;
            var target = near + AngleDifference(angle, near);
            var a = span.Start.Angle - target;
            var b = span.End.Angle - target;
            const double angleRoundoff = 2e-14;
            if (Math.Abs(a) > angleRoundoff && Math.Abs(b) > angleRoundoff && Math.Sign(a) == Math.Sign(b))
                continue;
            var candidate = Math.Abs(a) <= angleRoundoff ? new StepBandHit(span.Edge, span.Start.Parameter) :
                Math.Abs(b) <= angleRoundoff ? new StepBandHit(span.Edge, span.End.Parameter) :
                FindBandRoot(span, target, chart, topology);
            var point = At(candidate, topology);
            var edge = topology.Modeled[span.Edge];
            var start = new StepBandHit(span.Edge, edge.Interval.Min);
            var end = new StepBandHit(span.Edge, edge.Interval.Max);
            // Snap only when the nearby endpoint also lies on the chosen meridian.
            if (NearMeridian(start, point))
                candidate = start;
            else if (NearMeridian(end, point))
                candidate = end;
            if (found && hit != candidate && At(hit, topology).OffsetFrom(At(candidate, topology)).Length > tolerance)
                return false;
            hit = candidate;
            found = true;
        }
        return found;

        bool NearMeridian(StepBandHit endpoint, Point3d p)
        {
            var q = At(endpoint, topology);
            var (parameter, radius) = chart.Read(q);
            return Math.Abs(AngleDifference(parameter, angle)) * radius <= tolerance &&
                q.OffsetFrom(p).Length <= tolerance;
        }
    }

    private static StepBandHit FindBandRoot(StepBandSpan span, double target, BandCoordinates chart, StepFaceTopology topology)
    {
        var from = span.Start.Parameter;
        var to = span.End.Parameter;
        var rising = span.End.Angle > span.Start.Angle;
        var curve = topology.Modeled[span.Edge].Curve;
        for (var i = 0; i < 56; i++)
        {
            var middle = from * .5 + to * .5;
            if (middle == from || middle == to)
                break;
            var (parameter, _) = chart.Read(curve.Evaluate(middle));
            if ((AngleDifference(parameter, target) < 0) == rising)
                from = middle;
            else
                to = middle;
        }
        return new(span.Edge, from * .5 + to * .5);
    }

    private FaceRecord AppendBand(ulong id, ISurface3d surface, StepFaceBounds bounds, StepBandSeam band, bool reversed,
        StepFaceTopology topology, List<LoopRecord> loops)
    {
        var tolerance = GetFaceTolerance(id);
        var lowerVertex = topology.SeamVertex(band.Lower);
        var upperVertex = topology.SeamVertex(band.Upper);
        if (band.IsWound)
            return AppendWoundBand(id, surface, bounds, band, lowerVertex, upperVertex, reversed, topology, loops, tolerance);
        var lower = RotateToVertex(id, bounds.Edges[band.LowerLoop], lowerVertex, topology)
            .Select(use => new ParameterLoopUse(use.Edge, use.IsReversed)).ToArray();
        var upper = RotateToVertex(id, bounds.Edges[band.UpperLoop], upperVertex, topology)
            .Select(use => new ParameterLoopUse(use.Edge, use.IsReversed)).ToArray();
        if (band.CanSeatCylinderRims && surface is CylinderSurface3d cylinderSupport &&
            TryCloseSeatedCylinderBand(id, cylinderSupport, lower, upper, lowerVertex, upperVertex, tolerance,
                topology, loops, out var seatedForm, out var seatedLoop))
            return AppendAnalyticBandFace(seatedForm, seatedLoop);
        if (surface is PlacedRevolutionSurface3d revolution)
        {
            var projector = new SurfaceProjector(revolution);
            var start = Read(topology.Vertex(lowerVertex).Point);
            var end = Read(topology.Vertex(upperVertex).Point);
            if (!projector.TryProject(start, out var first, tolerance) || !projector.TryProject(end, out var last, tolerance) ||
                !(last.Parameters.Y > first.Parameters.Y))
                throw new StepGeometryException(id, "The winding boundaries do not bound a revolution band in profile order.");
            var revolutionLabel = new RevolutionFaceLabel(revolution);
            var rimUses = SpatialFaceUses([lower, upper], topology);
            if (!SurfaceBoundaryExtent.TryMeasure(revolutionLabel, rimUses, tolerance, out var revolutionExtent))
                throw new StepGeometryException(id, "The winding revolution boundaries have no usable extent.");
            var u = first.Parameters.X;
            var minV = Math.Min(revolutionExtent.Min.Y, first.Parameters.Y);
            var maxV = Math.Max(revolutionExtent.Max.Y, last.Parameters.Y);
            var revolutionForm = CreateAnalyticForm(id, revolutionLabel, new(u, minV, u + Math.Tau, maxV), tolerance);
            var range = new ParameterInterval(first.Parameters.Y, last.Parameters.Y);
            var loop = CloseAnalyticBand(id, revolutionForm, band.Axis, lower, upper,
                lowerVertex, upperVertex, range, tolerance, topology, loops);
            return AppendAnalyticBandFace(revolutionForm, loop);
        }
        var frame = surface is TorusSurface3d torus ? torus.Frame : AxialFrame(surface)!.Value;
        var a = frame.ToLocal(Read(topology.Vertex(lowerVertex).Point));
        var b = frame.ToLocal(Read(topology.Vertex(upperVertex).Point));
        var radial = frame.XAxis.Scale(a.X).Add(frame.YAxis.Scale(a.Y));
        if (!radial.TryNormalizeDirection(out var x) || !Frame3d.TryCreate(frame.Origin, x, frame.ZAxis.Cross(x), out var rotated))
            throw new StepGeometryException(id, "The winding boundaries start at an indeterminate meridian.");

        if (surface is TorusSurface3d ring)
        {
            var tubeStart = Math.Atan2(a.Z, double.Hypot(a.X, a.Y) - ring.MajorRadius);
            var torusLabel = new TorusFaceLabel(rotated, ring.MajorRadius, ring.MinorRadius, tubeStart);
            var windU = band.Axis == SurfaceParameterAxis.U;
            var transverse = windU ? Math.Atan2(b.Z, double.Hypot(b.X, b.Y) - ring.MajorRadius) - tubeStart :
                Math.Atan2(b.Y, b.X) - Math.Atan2(a.Y, a.X);
            if (transverse < 0)
                transverse += Math.Tau;
            var domain = windU ? new Bounds2d(0, 0, Math.Tau, transverse) : new(0, 0, transverse, Math.Tau);
            var torusForm = CreateAnalyticForm(id, torusLabel, domain, tolerance);
            var across = windU ? torusForm.ModeledDomain.V : torusForm.ModeledDomain.U;
            if (!windU && bounds.Edges.Count == 3)
            {
                var extra = bounds.Edges.Where((_, i) => i != band.LowerLoop && i != band.UpperLoop).Single();
                if (ReadIsolatedTorusTubeBand(torusForm, ring, lower, upper, extra, topology, tolerance) is not { } isolated)
                    throw new StepGeometryException(id, "The torus tube band hole is not isolated inside the selected seam chart.");
                var exterior = CloseBandLoop(id, torusForm.Spline, band.Axis, torusForm.ModeledDomain.V, across,
                    isolated.Lower, isolated.Upper, lowerVertex, upperVertex, tolerance, topology, loops);
                var holeIndex = loops.Count;
                loops.Add(isolated.Hole);
                return BrepConverter.CreateAnalyticFace(torusForm, [exterior, holeIndex], reversed);
            }
            var loop = CloseAnalyticBand(id, torusForm, band.Axis, lower, upper, lowerVertex, upperVertex, across, tolerance, topology, loops);
            return AppendAnalyticBandFace(torusForm, loop);
        }

        IBrepFaceLabel label = surface switch
        {
            CylinderSurface3d cylinder => new CylinderFaceLabel(rotated, cylinder.Radius),
            ConeSurface3d cone => new ConeFaceLabel(rotated, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereSurface3d sphere => new SphereFaceLabel(rotated, sphere.Radius),
            _ => throw new InvalidOperationException("The winding boundary requires an axial surface."),
        };
        var min = MeridionalParameter(a);
        var max = MeridionalParameter(b);
        if (!(max > min))
            throw new StepGeometryException(id, "The winding boundaries do not bound a band in natural chart order.");
        ParameterLoopUse[][] uses = [lower, upper];
        if (!SurfaceBoundaryExtent.TryMeasure(label, SpatialFaceUses(uses, topology), tolerance, out var extent))
            throw new StepGeometryException(id, "The winding boundaries have no usable analytic extent.");
        var form = CreateAnalyticForm(id, label, new(0, Math.Min(extent.Min.Y, min), Math.Tau, Math.Max(extent.Max.Y, max)), tolerance);
        var v0 = form.ToSplineParameters(new(0, min)).Y;
        var v1 = form.ToSplineParameters(new(0, max)).Y;
        var index = CloseAnalyticBand(id, form, band.Axis, lower, upper, lowerVertex, upperVertex, new(v0, v1), tolerance, topology, loops);
        return AppendAnalyticBandFace(form, index);

        FaceRecord AppendAnalyticBandFace(SurfaceSplineForm support, int loop)
        {
            var otherBounds = bounds.Edges.Where((_, i) => i != band.LowerLoop && i != band.UpperLoop).ToArray();
            return AppendAnalyticFaceBounds(id, support, loop, ToParameterUses(otherBounds), bounds.Vertices, reversed, topology, loops, tolerance);
        }

        double MeridionalParameter(Point3d local) =>
            surface is SphereSurface3d ? Math.Atan2(local.Z, double.Hypot(local.X, local.Y)) : local.Z;
    }

    private static int CloseAnalyticBand(ulong id, SurfaceSplineForm form, SurfaceParameterAxis axis,
        ParameterLoopUse[] lower, ParameterLoopUse[] upper, int lowerVertex, int upperVertex, ParameterInterval across,
        double tolerance, StepFaceTopology topology, List<LoopRecord> loops)
    {
        if (!BrepConverter.TryRecoverFittedParameterLoop(form.Spline, topology.Edges, lower, out var lowerRing, tolerance, form.ModeledDomain) ||
            !BrepConverter.TryRecoverFittedParameterLoop(form.Spline, topology.Edges, upper, out var upperRing, tolerance, form.ModeledDomain))
            throw new StepGeometryException(id, "The winding boundaries cannot be lifted onto the seam chart.");

        var wrap = axis == SurfaceParameterAxis.U ? form.ModeledDomain.U : form.ModeledDomain.V;
        return CloseBandLoop(id, form.Spline, axis, wrap, across, lowerRing, upperRing, lowerVertex, upperVertex, tolerance, topology, loops);
    }

    private static int CloseBandLoop(ulong id, BSplineSurface spline, SurfaceParameterAxis axis, ParameterInterval wrap,
        ParameterInterval across, LoopRecord lowerRing, LoopRecord upperRing, int lowerVertex, int upperVertex, double tolerance,
        StepFaceTopology topology, List<LoopRecord> loops)
    {
        var windU = axis == SurfaceParameterAxis.U;
        var first = windU ? wrap.Min : wrap.Max;
        var last = windU ? wrap.Max : wrap.Min;
        if (!MatchesBandEnds(lowerRing, first, last, across.Min, axis) ||
            !MatchesBandEnds(upperRing, last, first, across.Max, axis))
            throw new StepGeometryException(id, "The winding boundaries do not meet both sides of the seam in boundary order.");

        var edge = windU ? spline.CreateIsoCurveAtU(wrap.Min, across) : spline.CreateIsoCurveAtV(wrap.Min, across);
        topology.SetVertexReach(lowerVertex, edge.Evaluate(across.Min), tolerance);
        topology.SetVertexReach(upperVertex, edge.Evaluate(across.Max), tolerance);
        var seam = topology.AddSeam(edge, lowerVertex, upperVertex);
        var index = loops.Count;
        loops.Add(new([.. lowerRing.Trims, SeamTrim(seam, edge, axis, last, reversed: false),
            .. upperRing.Trims, SeamTrim(seam, edge, axis, first, reversed: true)]));
        return index;
    }

    internal static bool MatchesBandEnds(LoopRecord ring, double firstAlong, double lastAlong, double across, SurfaceParameterAxis axis)
    {
        var first = TrimEnd(ring.Trims[0], start: true);
        var last = TrimEnd(ring.Trims[^1], start: false);
        var slack = 1e-9 * Math.Max(1, Math.Abs(across));
        var windU = axis == SurfaceParameterAxis.U;
        return Math.Abs((windU ? first.X : first.Y) - firstAlong) <= 1e-8 &&
            Math.Abs((windU ? last.X : last.Y) - lastAlong) <= 1e-8 &&
            Math.Abs((windU ? first.Y : first.X) - across) <= slack &&
            Math.Abs((windU ? last.Y : last.X) - across) <= slack;
    }

    private static FaceBoundaryUse[] RotateToVertex(ulong id, FaceBoundaryUse[] ring, int vertex, StepFaceTopology topology)
    {
        var first = Array.FindIndex(ring, use => topology.StartVertex(use) == vertex);
        if (first < 0)
            throw new StepGeometryException(id, "The winding rim does not begin at its seam vertex.");
        var rotated = new FaceBoundaryUse[ring.Length];
        for (var i = 0; i < ring.Length; i++)
            rotated[i] = ring[(first + i) % ring.Length];
        return rotated;
    }

    private static Frame3d? AxialFrame(ISurface3d surface) => surface switch
    {
        CylinderSurface3d cylinder => cylinder.Frame,
        ConeSurface3d cone => cone.Frame,
        SphereSurface3d sphere => sphere.Frame,
        PlacedRevolutionSurface3d revolution when SurfaceChartAlignment.TryReadRevolutionFrame(revolution, out var frame) => frame,
        _ => null,
    };

    private static Point3d At(StepBandHit hit, StepFaceTopology topology) =>
        topology.Modeled[hit.Edge].Curve.Evaluate(hit.Parameter);

    private static double AngleDifference(double a, double b) => Math.IEEERemainder(a - b, Math.Tau);

    private readonly record struct StepBandHit(int Edge, double Parameter);
    private abstract record StepFaceSeam(SurfaceParameterAxis Axis);
    private sealed record StepBandSeam(int LowerLoop, int UpperLoop, StepBandHit Lower, StepBandHit Upper, SurfaceParameterAxis Axis,
        bool IsWound = false) : StepFaceSeam(Axis)
    {
        internal StepFittedSplineRims? FittedRims { get; init; }
        internal bool CanSeatCylinderRims { get; init; }
    }
    private sealed record StepFittedSplineRims(StepFittedSplineRim Lower, StepFittedSplineRim Upper);
    private readonly record struct StepBandSample(double Parameter, double Angle);
    private readonly record struct StepBandSpan(int Edge, StepBandSample Start, StepBandSample End);
    private readonly record struct StepBandVertex(StepBandHit Hit, double Angle, double Radius, Point3d Point);
    private sealed record StepBandTrace(int Direction, StepBandVertex[] Vertices, List<StepBandSpan> Spans);

    private readonly record struct BandCoordinates(Frame3d Frame, TorusSurface3d? Tube = null)
    {
        internal SurfaceParameterAxis Axis => Tube is null ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;

        internal (double Parameter, double Radius) Read(Point3d point)
        {
            var local = Frame.ToLocal(point);
            var radial = double.Hypot(local.X, local.Y);
            return Tube is { } torus
                ? (Math.Atan2(local.Z, radial - torus.MajorRadius) - torus.TubeStartRadians, torus.MinorRadius)
                : (Math.Atan2(local.Y, local.X), radial);
        }
    }
}
