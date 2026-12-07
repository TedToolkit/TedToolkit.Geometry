// Adapts SolidCore's constrained refinement in solidcore-tess/src/mesher/cdt.rs. See NOTICE.

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

internal sealed class SurfaceChartRefinement(BrepFace geometry, SurfaceMeshSizing.FaceSize size,
    BrepTessellationOptions options, int face, PeriodicFaceChart periodic = default)
{
    private const int MaxRounds = 16;
    private const double LongSideFactor = 1.5;
    private readonly BSplineSurface _surface = geometry.Surface;

    internal Result Run(List<Point2d> parameters, Point3d[] held, int[][] rings, Action<Side, double>? requestSplit,
        IReadOnlyList<(Point2d Parameters, double Tolerance)>? poleCandidates, bool keepVertexParameters,
        SurfaceChartPoles? poleChart = null)
    {
        var origin = _surface.ActiveSurfaceBounds.Min;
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
                    var capAngle = cap.Fans.Min(MinimumFanAngle);
                    var measured = Math.Min(capAngle, shapingLimit?.MinimumAngleRadians ?? double.PositiveInfinity);
                    var limiting = shapingLimit?.Reason ?? FaceShapingLimitReason.None;
                    if (capAngle + 1e-12 < options.MinimumTriangleAngleRadians.Value)
                        limiting |= FaceShapingLimitReason.PoleRing;
                    shapingLimit = limiting == FaceShapingLimitReason.None ? null : new(face, measured, limiting);
                }
                triangles = mesh.Interior() ?? throw InvalidChart();
                intrinsic = Measure(triangles, refine: true);
            }
            var actual = Measure(triangles, refine: false);
            var reason = cause;
            if (actual.FixedBoundary || intrinsic.FixedBoundary || intrinsic.Ratio <= 1 && actual.Ratio > 1)
                reason |= FaceRefinementLimitReason.FixedBoundary;
            var diagnostic = actual.Ratio > 1 || intrinsic.Ratio > 1
                ? new BrepFaceRefinementLimit(face, reason, actual.MaximumSag, Math.Max(actual.Ratio, intrinsic.Ratio))
                {
                    ChordTolerance = options.ChordTolerance,
                }
                : (BrepFaceRefinementLimit?)null;
            Point2d[]? vertexParameters = keepVertexParameters
                ? [.. parameters, .. sites.Skip(parameters.Count).Select(ToParameters)] : null;
            return new(samples.Skip(held.Length).Select(sample => sample.Position).ToArray(),
                [.. triangles.Select(mesh.GetTriangle), .. cap?.Fans ?? []], diagnostic, shapingLimit, vertexParameters);
        }

        double MinimumFanAngle(ChartTriangle triangle)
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
            var domain = _surface.ActiveSurfaceBounds;
            var p = periodic.Wrap(ToParameters(site), domain);
            var point = _surface.Evaluate(WithinDomain(domain.U, p.X), WithinDomain(domain.V, p.Y));
            return point.IsFinite ? point : throw new ArithmeticException($"The shaping point for face {face} is nonfinite.");
        }

        Error Measure(int[] triangles, bool refine)
        {
            flags.Clear();
            inspected.Clear();
            var maximumSag = 0d;
            var maximumRatio = 0d;
            var boundaryFailure = false;
            foreach (var index in triangles)
            {
                var t = mesh.GetTriangle(index);
                var a = Position(t.A);
                var b = Position(t.B);
                var c = Position(t.C);
                var center = Mean(sites[t.A], sites[t.B], sites[t.C]);
                var sample = Evaluate(ToParameters(center));
                var gap = sample.Position.OffsetFrom(Mean(a, b, c)).Length;
                var ratio = gap / options.ChordTolerance;
                if (options.FacetAngleRadians is double angle && gap > options.ChordTolerance * .001)
                {
                    var turn = Math.Max(Angle(t.A, t.B), Math.Max(Angle(t.B, t.C), Angle(t.C, t.A)));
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
                    var pa = Position(side.A);
                    var pb = Position(side.B);
                    // Reuse only the geometric sample. The held endpoints and size field still determine this pass's residual.
                    var mid = fixedSide ? Evaluate(ToParameters(middle)) : midpoints.Read(middle);
                    var chordMiddle = pa.Midpoint(pb);
                    var sag = mid.Position.OffsetFrom(chordMiddle).Length;
                    var excess = sag / options.ChordTolerance;
                    if (!fixedSide)
                    {
                        var local = SurfaceMeshSizing.Local(size.MaximumLength, options.MaximumEdgeLengthAt, chordMiddle);
                        excess = Math.Max(excess, pa.OffsetFrom(pb).Length / local / LongSideFactor);
                    }
                    Record(sag, excess);
                    if (excess > 1)
                    {
                        if (fixedSide)
                            boundaryFailure = true;
                        else if (refine)
                            flags.TryAdd(middle, new(index, mid));
                    }
                }
            }
            return new(maximumSag, maximumRatio, boundaryFailure);

            Point3d Position(int i) => refine || i >= held.Length ? samples[i].Position : held[i];

            double Angle(int i, int j) => samples[i].Normal is { } first && samples[j].Normal is { } second
                ? first.AngleTo(second) : 0;

            void Record(double sag, double ratio)
            {
                if (!double.IsFinite(sag) || double.IsNaN(ratio))
                    throw new ArithmeticException($"The refinement error for face {face} is nonfinite.");
                maximumSag = Math.Max(maximumSag, sag);
                maximumRatio = Math.Max(maximumRatio, ratio);
            }
        }
    }

    private SurfaceSample Evaluate(Point2d parameters)
    {
        var domain = _surface.ActiveSurfaceBounds;
        var wrapped = periodic.Wrap(parameters, domain);
        var u = WithinDomain(domain.U, wrapped.X);
        var v = WithinDomain(domain.V, wrapped.Y);
        var (point, du, dv) = _surface.EvaluateWithDerivatives(u, v);
        if (!point.IsFinite)
            throw new ArithmeticException($"Face {face} has a nonfinite point at ({u:R}, {v:R}).");
        return new(point, SurfaceMeshSizing.TryNormal(du, dv, out var normal) ? normal : null);
    }

    private double WithinDomain(ParameterInterval range, double value)
    {
        // The metric and its inverse can lose a few ulps at the far end of an interval.
        var allowance = 16 * (double.BitIncrement(1) - 1) *
            Math.Max(range.Length, Math.Max(Math.Abs(range.Min), Math.Abs(range.Max)));
        if (!double.IsFinite(value) || value < range.Min - allowance || value > range.Max + allowance)
            throw new ArgumentException($"The boundary or refinement parameters of face {face} lie outside its support.");
        return range.Clamp(value);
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
    private readonly record struct Error(double MaximumSag, double Ratio, bool FixedBoundary);
    internal sealed record Result(Point3d[] InteriorPoints, ChartTriangle[] Triangles, BrepFaceRefinementLimit? Diagnostic,
        BrepFaceShapingLimit? ShapingLimit, Point2d[]? VertexParameters);
}
