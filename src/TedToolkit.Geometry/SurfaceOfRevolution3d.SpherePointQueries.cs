namespace TedToolkit.Geometry;

public sealed partial class SurfaceOfRevolution3d
{
    private SurfacePointSolution[] SolveSphericalPoint(Point3d target, Point3d local, Bounds2d bounds,
        SurfacePointSearchOptions options)
    {
        if (bounds.Height == 0 && Math.Abs(bounds.Min.Y) == 90)
        {
            var pole = EvaluateSolution(bounds, target);
            return MeetsDistanceLimit(pole.Distance, options) ? [pole] : [];
        }

        var phase = Math.Atan2(local.Y, local.X) / RadiansPerDegree;
        var normal = options.Query == SurfacePointQuery.Normal;
        var sign = options.Query == SurfacePointQuery.Farthest ? -1 : 1;
        var azimuths = SphericalAzimuths(bounds.U, phase, normal, sign);
        var latitudes = bounds.V;
        var start = latitudes.Min * RadiansPerDegree;
        var end = latitudes.Max * RadiansPerDegree;
        var meridian = new CircularArc3d(new Circle3d(Frame3d.Identity, _secondRadius), start, end);
        var meridianOptions = MeridianSearchOptions(options) with { SingleResult = false };
        var candidates = new List<SurfacePointSolution>();
        foreach (var angle in azimuths)
        {
            if (start == end)
            {
                Add(new(new ParameterInterval(angle), latitudes));
                continue;
            }

            // Squared distance differs from meridian distance by the squared
            // transverse component of the target. Pass that component to the
            // curve query so its acceptance threshold remains in model units.
            var (sin, cos) = SinCosDegrees(angle);
            var meridianTarget = new Point3d(local.X * cos + local.Y * sin, local.Z, -local.X * sin + local.Y * cos);
            foreach (var solution in meridian.SolvePoint(meridianTarget, meridianOptions))
            {
                var v = new ParameterInterval(ToDegrees(solution.Parameters.Min), ToDegrees(solution.Parameters.Max));
                if (v.Length > 0 || Math.Abs(v.Min) != 90)
                    Add(new(new ParameterInterval(angle), v));
            }
        }

        if (latitudes.Min == -90)
            AddPole(-90);
        if (latitudes.Max == 90)
            AddPole(90);

        if (candidates.Count == 0)
            return [];
        var ordered = OrderStepSolutions(candidates).ToArray();
        if (!options.SingleResult && options.Query is SurfacePointQuery.Normal or SurfacePointQuery.Intersect)
            return ordered;
        var best = ordered.Min(solution => sign * solution.Distance);
        var limit = best + PointQueryRoundoff * Math.Abs(best) + (options.SingleResult ? 0 : options.DistanceTolerance);
        return options.SingleResult ? [ordered.First(solution => sign * solution.Distance <= limit)] :
            Array.FindAll(ordered, solution => sign * solution.Distance <= limit);

        double ToDegrees(double angle) => angle == start ? latitudes.Min : angle == end ? latitudes.Max : latitudes.Clamp(angle / RadiansPerDegree);

        void Add(Bounds2d parameters)
        {
            var solution = EvaluateSolution(parameters, target);
            if (!MeetsDistanceLimit(solution.Distance, options) || candidates.Exists(candidate => Contains(candidate.Parameters, parameters)))
                return;
            candidates.RemoveAll(candidate => Contains(parameters, candidate.Parameters));
            candidates.Add(solution);

            static bool Contains(Bounds2d outer, Bounds2d inner) =>
                outer.U.Contains(inner.Min.X) && outer.U.Contains(inner.Max.X) &&
                outer.V.Contains(inner.Min.Y) && outer.V.Contains(inner.Max.Y);
        }

        void AddPole(double latitude)
        {
            if (normal)
            {
                // At a pole only the meridian tangent remains. It is
                // perpendicular to the connector when its azimuth is in
                // quadrature with the target's projected azimuth.
                var poleAzimuths = new SortedSet<double>();
                AddPeriodicAzimuth(poleAzimuths, bounds.U, phase - 90);
                AddPeriodicAzimuth(poleAzimuths, bounds.U, phase + 90);
                foreach (var angle in poleAzimuths)
                    Add(new(new ParameterInterval(angle), new(latitude)));
                return;
            }

            // The pole is one spatial point. Classify it against all
            // inward meridians of the search rectangle.
            var component = azimuths.Max(angle => sign * SinCosDegrees(angle % 360 - phase).Cos);
            if (component < -PointQueryRoundoff ||
                Math.Abs(component) <= PointQueryRoundoff && sign * Math.Sign(latitude) * local.Z >= 0)
                Add(new(bounds.U, new(latitude)));
        }
    }

    private static SortedSet<double> SphericalAzimuths(ParameterInterval interval, double phase, bool normal, int sign)
    {
        var angles = new SortedSet<double>();
        if (interval.Length == 0)
        {
            angles.Add(interval.Min);
            return angles;
        }

        AddPeriodicAzimuth(angles, interval, sign > 0 ? phase : phase + 180);
        if (normal)
            AddPeriodicAzimuth(angles, interval, phase + 180);
        else
        {
            AddEnd(interval.Min, 1);
            AddEnd(interval.Max, -1);
            if (angles.Count == 0)
            {
                var first = sign * SinCosDegrees(interval.Min % 360 - phase).Cos;
                var last = sign * SinCosDegrees(interval.Max % 360 - phase).Cos;
                if (first >= last)
                    angles.Add(interval.Min);
                if (last >= first)
                    angles.Add(interval.Max);
            }
        }
        return angles;

        void AddEnd(double angle, int direction)
        {
            var (sin, cos) = SinCosDegrees(angle % 360 - phase);
            var slope = -sign * direction * sin;
            if (slope < -PointQueryRoundoff || Math.Abs(slope) <= PointQueryRoundoff && sign * cos >= 0)
                angles.Add(angle);
        }
    }

    private static void AddPeriodicAzimuth(SortedSet<double> angles, ParameterInterval interval, double phase)
    {
        const double angularRoundoff = PointQueryRoundoff * 360;
        var offset = (phase - interval.Min % 360) % 360;
        if (offset < 0)
            offset += 360;
        if (offset <= angularRoundoff || 360 - offset <= angularRoundoff)
        {
            angles.Add(interval.Min);
            if (interval.Length == 360)
                angles.Add(interval.Max);
        }
        else if (offset < interval.Length - angularRoundoff)
            angles.Add(interval.Min + offset);
        else if (offset <= interval.Length + angularRoundoff)
            angles.Add(interval.Max);
    }
}
