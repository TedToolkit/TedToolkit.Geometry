// Adapts SolidCore's constrained refinement in solidcore-tess/src/mesher/cdt.rs. See NOTICE.

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

internal sealed class SurfaceChartRefinement(BrepFace geometry, SurfaceMeshSizing.FaceSize size,
    BrepTessellationOptions options, int face, PeriodicFaceChart periodic = default)
{
    private const int MaxRounds = 16;
    private const double LongSideFactor = 1.5;
    private const double FacetAngleSagFactor = .001;
    private readonly BSplineSurface _surface = geometry.Surface;

    internal Result Run(List<Point2d> parameters, Point3d[] held, int[][] rings, Action<Side, double>? requestSplit,
        IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, bool keepVertexParameters,
        SurfaceChartPoles? poleChart = null, IReadOnlyList<int>? sharedBoundaryVertices = null)
    {
        var bounds = _surface.ActiveSurfaceBounds;
        var origin = bounds.Min;
        // Native planar faces use their unbounded affine evaluator. Keep the ordinary bounded
        // patch arithmetic when it already serves all held stations. If an authored plane trim
        // extends beyond the patch, evaluate the entire chart on the plane at its original UVs.
        PlanarSurface3d? authoredPlane = null;
        if (geometry.Plane is { } plane && parameters.Any(point =>
            !FitsSplineDomain(bounds.U, point.X) || !FitsSplineDomain(bounds.V, point.Y)))
        {
            if (!HasRoundoffOnlyPlaneLifts(plane, parameters, held))
                throw new ArgumentException($"The boundary parameters of face {face} do not lift to its held edge samples.");
            authoredPlane = plane;
        }
        var heldPoles = poleChart is null ? null : ReadCollapsedBoundaryDirections(parameters, held.Length);
        var speed = double.IsFinite(size.MaximumLength) && geometry.Plane is null && parameters.Count > 0
            ? SurfaceMeshSizing.Fastest(_surface, parameters.Select(p => periodic.Wrap(p, _surface.ActiveSurfaceBounds)).ToList(),
                size.MeanSpeed) : size.MeanSpeed;
        var cap = options is { MinimumTriangleAngleRadians: double poleAngle, MaximumInteriorPointsPerFace: > 0 } &&
                  geometry.Plane is null
            ? PoleCapLayout.TryCreate(_surface, parameters, held, rings, poleAngle, options.ChordTolerance, size.MaximumLength,
                options.MaximumInteriorPointsPerFace, requestSplit, poleCandidates, options.MaximumEdgeLengthAt, periodic, poleChart) : null;
        rings = cap?.Loops ?? rings;
        var sites = parameters.Select(ToMetric).ToList();
        var samples = parameters.Select(Evaluate).ToList();
        Seed();
        var mesh = PlanarTriangulation.Create(sites, rings) ?? throw InvalidChart();
        var cause = FaceRefinementLimitReason.None;
        var flags = new Dictionary<Point2d, Candidate>();
        var inspected = new HashSet<Side>();
        var midpoints = new MidpointSampleCache(site => Evaluate(ToParameters(site)));
        for (var round = 0; ; round++)
        {
            var triangles = mesh.Interior() ?? throw InvalidChart();
            var intrinsic = Measure(triangles, refine: true);
            if (flags.Count == 0)
            {
                if (intrinsic.Ratio > 1 && !intrinsic.FixedBoundary)
                    cause |= FaceRefinementLimitReason.ParameterResolution;
                return Finish(triangles, intrinsic);
            }
            if (samples.Count - held.Length >= options.MaximumInteriorPointsPerFace)
            {
                cause |= FaceRefinementLimitReason.PointBudget;
                return Finish(triangles, intrinsic);
            }
            if (round == MaxRounds)
            {
                cause |= FaceRefinementLimitReason.RoundLimit;
                return Finish(triangles, intrinsic);
            }

            var previous = samples.Count;
            foreach (var item in flags.OrderBy(item => item.Key.X).ThenBy(item => item.Key.Y))
            {
                if (samples.Count - held.Length >= options.MaximumInteriorPointsPerFace)
                    break;
                if (mesh.Insert(item.Key, item.Value.Hint))
                    samples.Add(item.Value.Sample);
            }
            if (samples.Count == previous)
            {
                cause |= FaceRefinementLimitReason.ParameterResolution;
                return Finish(triangles, intrinsic);
            }
        }

        Point2d ToMetric(Point2d p) => new((p.X - origin.X) * speed.X, (p.Y - origin.Y) * speed.Y);

        Point2d ToParameters(Point2d p) => new(origin.X + p.X / speed.X, origin.Y + p.Y / speed.Y);

        SurfaceSample Evaluate(Point2d p) => EvaluateChart(p, authoredPlane);

        Point2d ProbeSite(Point2d ordinary, int a, int b, int c = -1, IReadOnlyList<Point2d>? chart = null)
        {
            if (heldPoles is not { } poles)
                return ordinary;
            var first = Direction(poles, a);
            var second = Direction(poles, b);
            var third = c < 0 ? SurfaceSingularDirections.None : Direction(poles, c);
            if ((first | second | third) == SurfaceSingularDirections.None)
                return ordinary;

            // At a held pole the collapsed direction is free. The other corners choose its final sag probe.
            var coordinates = chart ?? sites;
            var pa = coordinates[a];
            var pb = coordinates[b];
            var pc = c < 0 ? default : coordinates[c];
            return new(MeanAlong(ordinary.X, pa.X, pb.X, pc.X, SurfaceSingularDirections.U),
                MeanAlong(ordinary.Y, pa.Y, pb.Y, pc.Y, SurfaceSingularDirections.V));

            static SurfaceSingularDirections Direction(SurfaceSingularDirections[] poles, int index) =>
                index < poles.Length ? poles[index] : SurfaceSingularDirections.None;

            double MeanAlong(double fallback, double x, double y, double z, SurfaceSingularDirections collapsed)
            {
                if (((first | second | third) & collapsed) == 0)
                    return fallback;
                var keepX = (first & collapsed) == 0;
                var keepY = (second & collapsed) == 0;
                var keepZ = c >= 0 && (third & collapsed) == 0;
                var count = (keepX ? 1 : 0) + (keepY ? 1 : 0) + (keepZ ? 1 : 0);
                return count == 0 ? fallback : (keepX ? x / count : 0) + (keepY ? y / count : 0) + (keepZ ? z / count : 0);
            }
        }

        void Seed()
        {
            var budget = options.MaximumInteriorPointsPerFace - (samples.Count - held.Length);
            if (budget <= 0 || held.Length == 0)
                return;
            var seeds = new List<Point2d>();
            var evaluated = new List<SurfaceSample>();
            SpatialSeedSpacing? spacing = null;
            foreach (var site in InteriorLattice.Scan(sites, rings, size.MaximumLength))
            {
                if (spacing is null)
                {
                    spacing = new(size.MaximumLength, held[0]);
                    foreach (var point in held)
                        spacing.AddBoundary(point);
                    for (var i = held.Length; i < samples.Count; i++)
                        spacing.AddBoundary(samples[i].Position);
                }
                var sample = Evaluate(ToParameters(site));
                var local = SurfaceMeshSizing.Local(size.MaximumLength, options.MaximumEdgeLengthAt, sample.Position);
                if (!spacing.TryAddSeed(sample.Position, local))
                    continue;
                // Leave the budget to adaptive refinement if the full seed set does not fit.
                if (seeds.Count == budget)
                    return;
                seeds.Add(site);
                evaluated.Add(sample);
            }
            sites.AddRange(seeds);
            samples.AddRange(evaluated);
        }

        Result Finish(int[] triangles, Error intrinsic)
        {
            BrepFaceShapingLimit? shapingLimit = null;
            if (options.MinimumTriangleAngleRadians.HasValue)
            {
                var positions = held.Concat(samples.Skip(held.Length).Select(sample => sample.Position)).ToList();
                var projector = new SurfaceProjector((ISurface3d?)geometry.Plane ?? _surface);
                var shaping = new SurfaceTriangleShaping(mesh, sites, positions, projector, ToParameters, ToMetric,
                    EvaluateShapePoint, requestSplit, options, face, size.MaximumLength, held.Length, cap);
                shapingLimit = shaping.Run(triangles);
                for (var i = samples.Count; i < sites.Count; i++)
                    samples.Add(Evaluate(ToParameters(sites[i])));
                if (cap is not null)
                {
                    var capAngle = cap.Fans.Min(MinimumAngle);
                    var measured = Math.Min(capAngle, shapingLimit?.MinimumAngleRadians ?? double.PositiveInfinity);
                    var limiting = shapingLimit?.Reason ?? FaceShapingLimitReason.None;
                    if (capAngle + 1e-12 < options.MinimumTriangleAngleRadians.Value)
                        limiting |= FaceShapingLimitReason.PoleRing;
                    shapingLimit = limiting == FaceShapingLimitReason.None ? null : new(face, measured, limiting);
                }
                triangles = mesh.Interior() ?? throw InvalidChart();
                if (heldPoles is null)
                    intrinsic = Measure(triangles, refine: true);
            }
            var ordinaryWithin = intrinsic.Ratio <= 1;
            var actual = Measure(triangles, refine: false, useHeldPositions: true);
            if (heldPoles is not null)
                intrinsic = HasDisplacedBoundary() ? Measure(triangles, refine: false) : actual;
            if (heldPoles is { } poleDirections && sharedBoundaryVertices is { } shared && periodic == default &&
                options is { MinimumTriangleAngleRadians: null, MaximumEdgeLengthAt: null } &&
                double.IsPositiveInfinity(size.MaximumLength) && cause == FaceRefinementLimitReason.None &&
                ordinaryWithin && intrinsic.Ratio > 1 &&
                TryRefinePoleSag(triangles, poleDirections, shared, actual.FixedSideSag,
                    Math.Max(actual.FixedSideRatio, intrinsic.FixedSideRatio)) is { } poleRefinement)
                return poleRefinement;

            var retained = triangles.Select(mesh.GetTriangle).ToArray();
            var flippedAfterPointBudget = false;
            if (geometry.Plane is null && periodic == default && cap is null && heldPoles is null &&
                rings.Length == 1 && retained.Length >= 2 &&
                options is { MinimumTriangleAngleRadians: null, MaximumEdgeLengthAt: null, FacetAngleRadians: null or Math.PI } &&
                double.IsPositiveInfinity(size.MaximumLength) &&
                sharedBoundaryVertices is { } fixedVertices && fixedVertices.Count == held.Length &&
                fixedVertices.Distinct().Count() == held.Length)
            {
                // The native final diagonal pass can resolve a residual after point insertion stops.
                // Work on the retained connectivity so failed changes leave the original CDT intact.
                List<Point2d> chart = [.. parameters, .. sites.Skip(parameters.Count).Select(ToParameters)];
                List<Point3d> positions = [.. held, .. samples.Skip(held.Length).Select(sample => sample.Position)];
                var sag = new StructuredMeshSag(ReadSagSample, static (_, _) => false);
                if (sag.TryFlipRegular(chart, positions, retained, options.ChordTolerance, mesh.IsConstraint) is { } flipped)
                {
                    try
                    {
                        var resolved = Measure(triangles, refine: false, retained: flipped);
                        var resolvedHeld = HasDisplacedBoundary()
                            ? Measure(triangles, refine: false, useHeldPositions: true, retained: flipped) : resolved;
                        if (resolved.Ratio <= Math.Max(1, intrinsic.Ratio) && resolvedHeld.Ratio <= Math.Max(1, actual.Ratio))
                        {
                            retained = flipped;
                            intrinsic = resolved;
                            actual = resolvedHeld;
                            // Keep the reached limit with the final measurements, even when the flip resolves it.
                            flippedAfterPointBudget = (cause & FaceRefinementLimitReason.PointBudget) != 0;
                        }
                    }
                    catch (Exception error) when (error is ArgumentException or ArithmeticException)
                    {
                        // A replacement probe can be unresolved in the metric chart's rounding.
                    }
                }
            }
            List<Point2d>? seamChart = null;
            var seamLimit = FaceRefinementLimitReason.None;
            if (periodic != default && geometry.Plane is null && cap is null && heldPoles is null &&
                poleChart is not null && sharedBoundaryVertices is { } seamVertices)
            {
                // The native seam prefix follows CDT and shaping. The managed limit covers all three stages.
                List<Point2d> chart = [.. parameters, .. sites.Skip(parameters.Count).Select(ToParameters)];
                List<Point3d> positions = [.. held, .. samples.Skip(held.Length).Select(sample => sample.Position)];
                var budget = Math.Max(0, Math.Min(options.MaximumInteriorPointsPerFace - (samples.Count - held.Length),
                    Array.MaxLength - chart.Count));
                var seamPoles = new SurfaceChartPoles(_surface, periodic, allowRoundoff: true);
                var sag = new StructuredMeshSag(ReadSagSample, (uv, axis) =>
                    !seamPoles.TryClassify(uv, axis, 0, out var collapsed) || collapsed);
                if (sag.SplitSeamAliases(chart, positions, retained, seamVertices, periodic, budget, mesh.IsConstraint) is { } seam)
                {
                    seamLimit = seam.Reason;
                    if (chart.Count > samples.Count)
                    {
                        var previous = samples.Count;
                        for (var i = previous; i < chart.Count; i++)
                        {
                            sites.Add(ToMetric(chart[i]));
                            samples.Add(Evaluate(chart[i]));
                        }

                        var refinedIntrinsic = Measure(triangles, refine: false, retained: seam.Triangles);
                        var refinedActual = Measure(triangles, refine: false, useHeldPositions: true, retained: seam.Triangles);
                        var needsRefinement = (refinedIntrinsic.Ratio > 1 || refinedActual.Ratio > 1) &&
                            (RefinementReason(refinedIntrinsic, refinedActual) == FaceRefinementLimitReason.None ||
                             intrinsic.Ratio <= 1 && refinedIntrinsic.Ratio > 1 && !refinedIntrinsic.FixedBoundary);
                        var requested = options.MinimumTriangleAngleRadians;
                        var minimum = requested.HasValue ? seam.Triangles.Min(MinimumAngle) : double.PositiveInfinity;
                        var needsShaping = requested is { } angle && minimum + 1e-12 < angle &&
                            (shapingLimit is null || shapingLimit.Value.MinimumAngleRadians + 1e-12 >= angle);
                        var atCapacity = chart.Count - previous == budget ||
                            (seamLimit & FaceRefinementLimitReason.PointBudget) != 0;
                        if (!atCapacity && (needsRefinement || needsShaping))
                        {
                            // Leave this case to the existing chart path while the final stage cannot resolve the new criterion.
                            samples.RemoveRange(previous, samples.Count - previous);
                            sites.RemoveRange(previous, sites.Count - previous);
                            seamLimit = FaceRefinementLimitReason.None;
                        }
                        else
                        {
                            retained = seam.Triangles;
                            seamChart = chart;
                            intrinsic = refinedIntrinsic;
                            actual = refinedActual;
                            if (needsRefinement)
                                seamLimit |= FaceRefinementLimitReason.PointBudget;
                            if (shapingLimit.HasValue || needsShaping)
                            {
                                var shapeReason = shapingLimit?.Reason ?? FaceShapingLimitReason.None;
                                if (needsShaping)
                                    shapeReason |= FaceShapingLimitReason.PointBudget;
                                shapingLimit = new(face, minimum, shapeReason);
                            }
                        }
                    }
                }
            }

            var reason = RefinementReason(intrinsic, actual) | seamLimit;
            // A directional residual may remain when the retained chart has no eligible interior side.
            if (heldPoles is not null && intrinsic.Ratio > 1 && reason == FaceRefinementLimitReason.None)
                reason = FaceRefinementLimitReason.ParameterResolution;
            var diagnostic = flippedAfterPointBudget || actual.Ratio > 1 || intrinsic.Ratio > 1 ||
                             seamLimit != FaceRefinementLimitReason.None
                ? new BrepFaceRefinementLimit(face, reason, actual.MaximumSag, Math.Max(actual.Ratio, intrinsic.Ratio))
                {
                    ChordTolerance = options.ChordTolerance,
                }
                : (BrepFaceRefinementLimit?)null;
            Point2d[]? vertexParameters = keepVertexParameters
                ? seamChart?.ToArray() ?? [.. parameters, .. sites.Skip(parameters.Count).Select(ToParameters)] : null;
            return new(samples.Skip(held.Length).Select(sample => sample.Position).ToArray(),
                cap is null ? retained : [.. retained, .. cap.Fans], diagnostic, shapingLimit, vertexParameters);

            FaceRefinementLimitReason RefinementReason(Error measuredIntrinsic, Error measuredActual) =>
                measuredActual.FixedBoundary || measuredIntrinsic.FixedBoundary ||
                measuredIntrinsic.Ratio <= 1 && measuredActual.Ratio > 1
                    ? cause | FaceRefinementLimitReason.FixedBoundary : cause;

            StructuredMeshSag.Sample? ReadSagSample(Point2d uv)
            {
                try
                {
                    var sample = Evaluate(uv);
                    return new(sample.Position, sample.Normal);
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException)
                {
                    return null;
                }
            }
        }

        Result? TryRefinePoleSag(int[] triangles, SurfaceSingularDirections[] poleDirections, IReadOnlyList<int> shared,
            double fixedSideSag, double fixedSideRatio)
        {
            var budget = Math.Min(options.MaximumInteriorPointsPerFace - (samples.Count - held.Length),
                Array.MaxLength - sites.Count);
            if (budget <= 0 || rings.Length != 1 || parameters.Count != held.Length || shared.Count != held.Length)
                return null;

            var retained = new List<ChartTriangle>(triangles.Length);
            var collapsed = new List<ChartTriangle>();
            foreach (var index in triangles)
            {
                var triangle = mesh.GetTriangle(index);
                var (a, b, c) = triangle;
                if (!SharesIndex(a, b) && !SharesIndex(b, c) && !SharesIndex(c, a))
                    retained.Add(triangle);
                else if (SharesPole(a, b) || SharesPole(b, c) || SharesPole(c, a))
                    collapsed.Add(triangle);
                else
                    return null;
            }
            if (retained.Count < 2 || collapsed.Count == 0)
                return null;

            var boundary = parameters.ToArray();
            var interior = sites.Skip(held.Length).Select(ToParameters).ToArray();
            var directions = boundary.Select((uv, index) => (uv, index)).ToDictionary(
                item => item.uv, item => poleDirections[item.index]);
            var sag = new StructuredMeshSag(ReadSample, (uv, axis) =>
                (directions.GetValueOrDefault(uv) &
                 (axis == SurfaceParameterAxis.U ? SurfaceSingularDirections.U : SurfaceSingularDirections.V)) != 0);
            var start = new FaceChartGrid(interior, [.. retained]);
            if (sag.Apply(boundary, held, start, options.ChordTolerance, budget, flip: false) is not { } refined ||
                refined.Grid.Interior.Length == interior.Length)
                return null;

            Point2d[] chart = [.. boundary, .. refined.Grid.Interior];
            var winding = new PlanarPredicates(chart);
            var newSamples = refined.Grid.Interior.Skip(interior.Length).Select(Evaluate).ToArray();
            Point3d[] interiorPositions = [.. samples.Skip(held.Length).Select(sample => sample.Position),
                .. newSamples.Select(sample => sample.Position)];
            Point3d[] positions = [.. held, .. interiorPositions];
            if (refined.Grid.Triangles.Any(t => winding.Orientation(t.A, t.B, t.C) <= 0 ||
                positions[t.A] == positions[t.B] || positions[t.B] == positions[t.C] || positions[t.C] == positions[t.A]))
                return null;
            if (options.FacetAngleRadians is double facetLimit && facetLimit < Math.PI && !PreservesFacetAngle(facetLimit))
                return null;

            // Keep the original collapsed facets for the caller's welded boundary-coverage check.
            var diagnostic = sag.MeasureLimit(face, boundary, held, refined, options.ChordTolerance, thinning: null);
            if (diagnostic is null)
            {
                var (maximum, unmeasured) = sag.Measure(boundary, held, refined.Grid);
                if (maximum > options.ChordTolerance || unmeasured > 0)
                    diagnostic = new BrepFaceRefinementLimit(face, FaceRefinementLimitReason.ParameterResolution,
                        maximum, maximum / options.ChordTolerance)
                    {
                        ChordTolerance = options.ChordTolerance,
                        UnmeasuredSampleCount = unmeasured,
                    };
            }
            // Splitting an interior side does not remove a departure on an unchanged held side.
            if (diagnostic is not null || fixedSideRatio > 1)
            {
                var report = diagnostic ?? new BrepFaceRefinementLimit(face, FaceRefinementLimitReason.None, 0, 0)
                {
                    ChordTolerance = options.ChordTolerance,
                };
                diagnostic = report with
                {
                    Reason = fixedSideRatio > 1 ? report.Reason | FaceRefinementLimitReason.FixedBoundary : report.Reason,
                    MaximumChordError = Math.Max(report.MaximumChordError, fixedSideSag),
                    MaximumCriterionRatio = Math.Max(report.MaximumCriterionRatio, fixedSideRatio),
                };
            }
            return new(interiorPositions, [.. refined.Grid.Triangles, .. collapsed], diagnostic, null,
                keepVertexParameters ? chart : null);

            bool SharesIndex(int a, int b) => a < held.Length && b < held.Length && shared[a] == shared[b];

            bool SharesPole(int a, int b) => SharesIndex(a, b) && (poleDirections[a] & poleDirections[b]) != 0;

            bool PreservesFacetAngle(double angle)
            {
                // The sag pass uses normal-projected distance to choose sides. Check only the
                // requested facet criterion here, using the same centroid trigger as ordinary refinement.
                foreach (var (a, b, c) in refined.Grid.Triangles)
                {
                    var centroid = ProbeSite(Mean(chart[a], chart[b], chart[c]), a, b, c, chart);
                    if (ReadSample(centroid) is not { } surface)
                        return false;
                    var pa = Sample(a);
                    var pb = Sample(b);
                    var pc = Sample(c);
                    var gap = Math.Max(surface.Position.OffsetFrom(Mean(positions[a], positions[b], positions[c])).Length,
                        surface.Position.OffsetFrom(Mean(pa.Position, pb.Position, pc.Position)).Length);
                    if (!double.IsFinite(gap))
                        return false;
                    if (gap <= options.ChordTolerance * FacetAngleSagFactor)
                        continue;
                    if (!HasFacetNormal(a, pa) || !HasFacetNormal(b, pb) || !HasFacetNormal(c, pc) ||
                        !(MaximumFacetTurn(pa.Normal, pb.Normal, pc.Normal) <= angle))
                        return false;
                }
                return true;

                SurfaceSample Sample(int i) => i < samples.Count ? samples[i] : newSamples[i - samples.Count];
                bool HasFacetNormal(int i, SurfaceSample sample) => sample.Normal.HasValue ||
                    (i < poleDirections.Length && poleDirections[i] != SurfaceSingularDirections.None);
            }

            StructuredMeshSag.Sample? ReadSample(Point2d uv)
            {
                try
                {
                    var sample = Evaluate(uv);
                    return new(sample.Position, sample.Normal);
                }
                catch (Exception error) when (error is ArgumentException or ArithmeticException)
                {
                    return null;
                }
            }
        }

        bool HasDisplacedBoundary()
        {
            for (var i = 0; i < held.Length; i++)
                if (held[i] != samples[i].Position)
                    return true;
            return false;
        }

        double MinimumAngle(ChartTriangle triangle)
        {
            var a = Position(triangle.A);
            var b = Position(triangle.B);
            var c = Position(triangle.C);
            if (a == b || b == c || c == a)
                return double.PositiveInfinity;
            return Math.Min(TriangleShapeGeometry.Angle(a, b, c),
                Math.Min(TriangleShapeGeometry.Angle(b, c, a), TriangleShapeGeometry.Angle(c, a, b)));

            Point3d Position(int i) => i < held.Length ? held[i] : samples[i].Position;
        }

        Point3d EvaluateShapePoint(Point2d site)
        {
            var p = ToParameters(site);
            var (u, v) = authoredPlane is null ? ReadSplineParameters(p) : (U: p.X, V: p.Y);
            var point = authoredPlane is null ? _surface.Evaluate(u, v) : authoredPlane.Evaluate(u, v);
            return point.IsFinite ? point : throw new ArithmeticException($"The shaping point for face {face} is nonfinite.");
        }

        Error Measure(int[] triangles, bool refine, bool useHeldPositions = false, ChartTriangle[]? retained = null)
        {
            flags.Clear();
            inspected.Clear();
            var maximumSag = 0d;
            var maximumRatio = 0d;
            var fixedSideSag = 0d;
            var fixedSideRatio = 0d;
            var count = retained?.Length ?? triangles.Length;
            for (var cursor = 0; cursor < count; cursor++)
            {
                var index = retained is null ? triangles[cursor] : cursor;
                var t = retained is null ? mesh.GetTriangle(index) : retained[cursor];
                var a = Position(t.A);
                var b = Position(t.B);
                var c = Position(t.C);
                // The initial CDT pass probes and inserts at ordinary chart means (mesher/cdt.rs::refine_sag).
                // The residual on the retained facets uses the directional mean from mesher/sag.rs.
                var center = Mean(sites[t.A], sites[t.B], sites[t.C]);
                var centroidProbe = refine ? center : ProbeSite(center, t.A, t.B, t.C);
                var sample = Evaluate(ToParameters(centroidProbe));
                var chordCenter = Mean(a, b, c);
                var gap = Sag(sample, chordCenter, useHeldPositions
                    ? Mean(samples[t.A].Position, samples[t.B].Position, samples[t.C].Position) : chordCenter);
                var ratio = gap / options.ChordTolerance;
                if (options.FacetAngleRadians is double angle && gap > options.ChordTolerance * FacetAngleSagFactor)
                {
                    var turn = MaximumFacetTurn(samples[t.A].Normal, samples[t.B].Normal, samples[t.C].Normal);
                    ratio = Math.Max(ratio, turn / angle);
                }
                Record(gap, ratio);
                if (refine && ratio > 1)
                {
                    if (options.MinimumTriangleAngleRadians is null)
                        flags.TryAdd(center, new(index, sample));
                    else
                    {
                        // Shape refinement starts from the same centroid-or-sides policy as the native mesh path.
                        var location = mesh.LocateForShaping(center, index);
                        if (location.IsInside && (location.Side is not { } side || !mesh.IsConstraint(side)))
                        {
                            flags.TryAdd(center, new(index, sample));
                            continue;
                        }
                    }
                }

                for (var i = 0; i < 3; i++)
                {
                    var side = t.GetSide(i);
                    if (!inspected.Add(side))
                        continue;
                    var fixedSide = mesh.IsConstraint(side);
                    var middle = Midpoint(sites[side.A], sites[side.B]);
                    var sideProbe = refine ? middle : ProbeSite(middle, side.A, side.B);
                    var pa = Position(side.A);
                    var pb = Position(side.B);
                    // Cache the geometric probe, keeping the held endpoints and size field specific to this pass.
                    var mid = fixedSide ? Evaluate(ToParameters(sideProbe)) : midpoints.Read(sideProbe);
                    var chordMiddle = pa.Midpoint(pb);
                    var sag = Sag(mid, chordMiddle, useHeldPositions
                        ? samples[side.A].Position.Midpoint(samples[side.B].Position) : chordMiddle);
                    var excess = sag / options.ChordTolerance;
                    if (!fixedSide)
                    {
                        var local = SurfaceMeshSizing.Local(size.MaximumLength, options.MaximumEdgeLengthAt, chordMiddle);
                        excess = Math.Max(excess, pa.OffsetFrom(pb).Length / local / LongSideFactor);
                    }
                    Record(sag, excess);
                    if (fixedSide)
                    {
                        fixedSideSag = Math.Max(fixedSideSag, sag);
                        fixedSideRatio = Math.Max(fixedSideRatio, excess);
                    }
                    else if (excess > 1 && refine)
                        flags.TryAdd(middle, new(index, mid));
                }
            }
            return new(maximumSag, maximumRatio, fixedSideSag, fixedSideRatio);

            Point3d Position(int i) => useHeldPositions && i < held.Length ? held[i] : samples[i].Position;

            double Sag(SurfaceSample sample, Point3d chord, Point3d intrinsicChord)
            {
                var gap = sample.Position.OffsetFrom(chord);
                // Native sag measures the normal departure of the held facet. Leave the intrinsic
                // chart criterion and differences at coordinate roundoff on their existing metric.
                if (chord != intrinsicChord && sample.Normal is { } normal)
                {
                    var scale = Math.Max(chord.MaximumMagnitude, intrinsicChord.MaximumMagnitude);
                    var roundoff = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(128)).High;
                    var movement = (new RoundedVector3d(chord) - new RoundedVector3d(intrinsicChord)).ScaledLength();
                    if (movement.Low > roundoff)
                    {
                        var projected = Math.Abs(gap.Dot(normal));
                        if (double.IsFinite(projected))
                            return projected;
                    }
                }
                return gap.Length;
            }

            void Record(double sag, double ratio)
            {
                if (!double.IsFinite(sag) || double.IsNaN(ratio))
                    throw new ArithmeticException($"The refinement error for face {face} is nonfinite.");
                maximumSag = Math.Max(maximumSag, sag);
                maximumRatio = Math.Max(maximumRatio, ratio);
            }
        }
    }

    private static double MaximumFacetTurn(Vector3d? a, Vector3d? b, Vector3d? c) =>
        Math.Max(Angle(a, b), Math.Max(Angle(b, c), Angle(c, a)));

    private static double Angle(Vector3d? a, Vector3d? b) => a is { } first && b is { } second
        ? first.AngleTo(second) : 0;

    private SurfaceSingularDirections[]? ReadCollapsedBoundaryDirections(IReadOnlyList<Point2d> parameters, int heldCount)
    {
        if (heldCount == 0)
            return null;
        var domain = _surface.ActiveSurfaceBounds;
        // An end of the active rectangle is a pole only when its clamped control row is a single Cartesian point.
        var minU = Collapsed(alongU: false, atEnd: false, domain.Min.X);
        var maxU = Collapsed(alongU: false, atEnd: true, domain.Max.X);
        var minV = Collapsed(alongU: true, atEnd: false, domain.Min.Y);
        var maxV = Collapsed(alongU: true, atEnd: true, domain.Max.Y);
        if (!(minU || maxU || minV || maxV))
            return null;

        SurfaceSingularDirections[]? result = null;
        for (var index = 0; index < heldCount; index++)
        {
            var point = periodic.Wrap(parameters[index], domain);
            var direction = SurfaceSingularDirections.None;
            if (minV && point.Y == domain.Min.Y || maxV && point.Y == domain.Max.Y)
                direction |= SurfaceSingularDirections.U;
            if (minU && point.X == domain.Min.X || maxU && point.X == domain.Max.X)
                direction |= SurfaceSingularDirections.V;
            if (direction != SurfaceSingularDirections.None)
                (result ??= new SurfaceSingularDirections[heldCount])[index] = direction;
        }
        return result;

        bool Collapsed(bool alongU, bool atEnd, double across)
        {
            var knots = alongU ? _surface.KnotsV : _surface.KnotsU;
            if ((atEnd ? knots[^1] : knots[0]) != across)
                return false;
            var width = _surface.ControlPointCountV;
            var count = alongU ? _surface.ControlPointCountU : width;
            var stride = alongU ? width : 1;
            var first = !atEnd ? 0 : alongU ? width - 1 : (_surface.ControlPointCountU - 1) * width;
            var controls = _surface.ControlPoints;
            var point = controls[first];
            for (var i = 1; i < count; i++)
                if (controls[first + i * stride] != point)
                    return false;
            return true;
        }
    }

    private bool HasRoundoffOnlyPlaneLifts(PlanarSurface3d plane, List<Point2d> parameters, Point3d[] held)
    {
        if (parameters.Count != held.Length)
            return false;
        var chordLimit = ((RoundedInterval)options.ChordTolerance).TightMultiply(1e-8).Low;
        for (var i = 0; i < held.Length; i++)
        {
            var uv = parameters[i];
            if (!held[i].IsFinite || !plane.TryGetPointBounds(uv, out var lift))
                return false;
            var uScale = ((RoundedInterval)Math.Abs(uv.X)).TightMultiply(plane.AxisU.MaximumMagnitude).High;
            var vScale = ((RoundedInterval)Math.Abs(uv.Y)).TightMultiply(plane.AxisV.MaximumMagnitude).High;
            var scale = Math.Max(Math.Max(plane.Origin.MaximumMagnitude, held[i].MaximumMagnitude), Math.Max(uScale, vScale));
            if (!double.IsFinite(scale))
                return false;
            // Bound the physical lift, including coordinate projection roundoff, independently of the
            // narrow parameter extent. The existing chord-scale roundoff cap also limits large placements.
            var reach = Math.Min(chordLimit, ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(128)).Low);
            var lifted = new RoundedVector3d(new(lift.Min.X, lift.Max.X), new(lift.Min.Y, lift.Max.Y), new(lift.Min.Z, lift.Max.Z));
            if (!((lifted - new RoundedVector3d(held[i])).ScaledLength().High <= reach))
                return false;
        }
        return true;
    }

    private SurfaceSample EvaluateChart(Point2d parameters, PlanarSurface3d? authoredPlane)
    {
        var (u, v) = authoredPlane is null ? ReadSplineParameters(parameters) : (U: parameters.X, V: parameters.Y);
        var (point, du, dv) = authoredPlane is null ? _surface.EvaluateWithDerivatives(u, v) : authoredPlane.EvaluateWithDerivatives(u, v);
        if (!point.IsFinite)
            throw new ArithmeticException($"Face {face} has a nonfinite point at ({u:R}, {v:R}).");
        return new(point, SurfaceMeshSizing.TryNormal(du, dv, out var normal) ? normal : null);
    }

    private (double U, double V) ReadSplineParameters(Point2d parameters)
    {
        var domain = _surface.ActiveSurfaceBounds;
        var wrapped = periodic.Wrap(parameters, domain);
        return (WithinDomain(domain.U, wrapped.X), WithinDomain(domain.V, wrapped.Y));
    }

    private double WithinDomain(ParameterInterval range, double value)
    {
        if (!FitsSplineDomain(range, value))
            throw new ArgumentException($"The boundary or refinement parameters of face {face} lie outside its support.");
        return range.Clamp(value);
    }

    private static bool FitsSplineDomain(ParameterInterval range, double value)
    {
        // The metric and its inverse can lose a few ulps at the far end of an interval.
        var allowance = 16 * (double.BitIncrement(1) - 1) *
            Math.Max(range.Length, Math.Max(Math.Abs(range.Min), Math.Abs(range.Max)));
        return double.IsFinite(value) && value >= range.Min - allowance && value <= range.Max + allowance;
    }

    private NotSupportedException InvalidChart() => new($"Cannot tessellate face {face}: the chart constraints cannot be triangulated.");

    private static Point2d Midpoint(Point2d a, Point2d b) =>
        new(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5));

    private static Point2d Mean(Point2d a, Point2d b, Point2d c) =>
        new(a.X / 3 + b.X / 3 + c.X / 3, a.Y / 3 + b.Y / 3 + c.Y / 3);

    private static Point3d Mean(Point3d a, Point3d b, Point3d c) =>
        a.Along(b.OffsetFrom(a).Divide(3).Add(c.OffsetFrom(a).Divide(3)), 1);

    internal sealed class MidpointSampleCache(Func<Point2d, SurfaceSample> evaluate)
    {
        // Bound the per-face memory even when the refinement visited many short-lived sides.
        private const int MaximumSamples = 4096;
        private Dictionary<Point2d, SurfaceSample>? _samples;

        internal SurfaceSample Read(Point2d midpoint)
        {
            var samples = _samples ??= [];
            if (samples.TryGetValue(midpoint, out var sample))
                return sample;

            sample = evaluate(midpoint);
            if (samples.Count < MaximumSamples)
                samples.Add(midpoint, sample);
            return sample;
        }
    }

    internal readonly record struct SurfaceSample(Point3d Position, Vector3d? Normal);
    private readonly record struct Candidate(int Hint, SurfaceSample Sample);
    private readonly record struct Error(double MaximumSag, double Ratio, double FixedSideSag, double FixedSideRatio)
    {
        internal bool FixedBoundary => FixedSideRatio > 1;
    }
    internal sealed record Result(Point3d[] InteriorPoints, ChartTriangle[] Triangles, BrepFaceRefinementLimit? Diagnostic,
        BrepFaceShapingLimit? ShapingLimit, Point2d[]? VertexParameters);
}
