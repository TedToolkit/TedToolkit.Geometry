// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_revolution/p3.rs::drop_point_fast_using and far_side_drop.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceOfRevolution3d
{
    // At each V station the closest rotation is the target's angle for a positive
    // radius and its opposite for a negative radius. Both angles must be available
    // to exclude a better constrained minimum on an angular edge of the rectangle.
    private bool TrySolveFarSideDrop(Point3d target, Point3d local, double radius, Bounds2d bounds,
        SurfacePointSearchOptions options, out SurfacePointSolution[] solutions)
    {
        solutions = [];
        var tolerance = options.DistanceTolerance;
        if (options.Query is not (SurfacePointQuery.Closest or SurfacePointQuery.Intersect) ||
            radius <= tolerance || radius < EffectiveZero * (1 + target.MaximumMagnitude) || bounds.Height == 0 ||
            !(_circularProfile && _secondRadius > _firstRadius || _profile is { IsClamped: true } profile && InStartPlane(profile)))
            return false;

        var phase = ReadSweepAngle(local.X, local.Y);
        if (!StepDomain.U.ContainsPeriodic(phase, 360, out var start) ||
            !StepDomain.U.ContainsPeriodic(start.Value + 180, 360, out var opposite))
            return false;
        var direct = new SortedSet<double>();
        var mirrored = new SortedSet<double>();
        AddPeriodicAzimuth(direct, bounds.U, start.Value);
        AddPeriodicAzimuth(mirrored, bounds.U, opposite.Value);
        if (direct.Count == 0 || mirrored.Count == 0)
            return false;

        var generator = GetSplineGenerator();
        if (!HasNegativeRadiusHull(generator, tolerance))
            return false;
        var first = ConvertStepToSpline(bounds.Min.X, bounds.Min.Y).Y;
        var last = ConvertStepToSpline(bounds.Max.X, bounds.Max.Y).Y;
        var interval = new ParameterInterval(Math.Min(first, last), Math.Max(first, last));
        if (!(interval.Length > 0))
            return false;

        var foot = Frame.Origin.Along(Frame.ZAxis, local.Z);
        var near = foot.Along(Frame.XAxis, radius);
        var far = new Point3d(2 * foot.X - near.X, 2 * foot.Y - near.Y, 2 * foot.Z - near.Z);
        if (!(near.IsFinite && far.IsFinite))
            return false;
        var search = MeridianSearchOptions(options) with { SingleResult = false };
        var nearDrops = generator.SolvePoint(near, search, interval);
        var farDrops = generator.SolvePoint(far, search, interval);
        var candidates = new List<SurfacePointSolution>();
        if (!Collect(nearDrops, direct, false))
            return false;
        var before = candidates.Count;
        if (!Collect(farDrops, mirrored, true) || candidates.Count == before)
            return false;

        var ordered = OrderStepSolutions(candidates).ToArray();
        if (options.Query == SurfacePointQuery.Intersect && !options.SingleResult)
        {
            solutions = ordered;
            return true;
        }
        var best = ordered.Min(candidate => candidate.Distance);
        var limit = best + PointQueryRoundoff * best + (options.SingleResult ? 0 : tolerance);
        solutions = options.SingleResult ? [ordered.First(candidate => candidate.Distance <= limit)] :
            Array.FindAll(ordered, candidate => candidate.Distance <= limit);
        return true;

        bool Collect(CurvePointSolution[] drops, SortedSet<double> angles, bool pastAxis)
        {
            foreach (var drop in drops)
            {
                // The sign can change over a solution interval. Let the rectangular
                // solver resolve those families and contacts at the collapsed axis.
                if (drop.IsRange)
                    return false;
                var t = drop.Parameters.Min;
                var radial = generator.Evaluate(t).OffsetFrom(Frame.Origin).Dot(Frame.XAxis);
                if (Math.Abs(radial) <= tolerance)
                    return false;
                if (pastAxis && !(radial < -tolerance))
                    continue;
                var v = bounds.V.Clamp(ConvertSplineToStep(new(0, t)).Y);
                foreach (var angle in angles)
                {
                    var hit = EvaluateSolution(new(new Point2d(angle, v), new Point2d(angle, v)), target);
                    if (MeetsDistanceLimit(hit.Distance, options))
                        candidates.Add(hit);
                }
            }
            return true;
        }
    }

    // A transverse generator component changes the minimizing swing. Even tiny
    // deviations admitted by STEP inversion can exceed the requested distance.
    private bool InStartPlane(BSplineCurve generator)
    {
        foreach (var control in generator.ControlPoints)
            if (Frame.ToLocal(control).Y != 0)
                return false;
        return true;
    }

    // nurbs/nurbs_crv.rs::piece_slack, for the full clamped generator hull.
    // The managed net stores Euclidean poles and separate positive weights.
    private bool HasNegativeRadiusHull(BSplineCurve generator, double tolerance)
    {
        var controls = generator.ControlPoints;
        var weights = generator.Weights;
        var scale = 0d;
        var weighted = 0d;
        var minimum = double.PositiveInfinity;
        var maximum = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var weight = weights.IsEmpty ? 1 : weights[i];
            scale = Math.Max(scale, controls[i].MaximumMagnitude);
            weighted = Math.Max(weighted, controls[i].MaximumMagnitude * weight);
            minimum = Math.Min(minimum, weight);
            maximum = Math.Max(maximum, weight);
        }
        scale = Math.BitIncrement(scale);
        var steps = 32d * generator.Degree + 2;
        var relative = Math.BitIncrement(Gamma(steps));
        var absolute = Math.BitIncrement(Math.BitIncrement(steps * double.Epsilon) * Math.BitIncrement(1 + relative));
        var dx = Math.BitIncrement(Math.BitIncrement(relative * weighted) + absolute);
        var dw = Math.BitIncrement(Math.BitIncrement(relative * maximum) + absolute);
        var denominator = Math.BitDecrement(minimum - dw);
        if (!(denominator > 0 && double.IsFinite(denominator)))
            return false;
        var error = Math.BitIncrement(Math.BitIncrement(dx + Math.BitIncrement(scale * dw)) / denominator);
        var division = Math.BitIncrement(Math.BitIncrement(Math.BitIncrement(Gamma(1)) * Math.BitIncrement(scale + error)) + double.Epsilon);
        var allowance = Math.BitIncrement(error + division);
        if (!double.IsFinite(allowance))
            return false;
        foreach (var point in controls)
            if (point.OffsetFrom(Frame.Origin).Dot(Frame.XAxis) + allowance < -tolerance)
                return true;
        return false;

        static double Gamma(double count)
        {
            var product = count * 1.1102230246251565e-16;
            return product / (1 - product);
        }
    }
}
