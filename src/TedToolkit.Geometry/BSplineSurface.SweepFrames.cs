// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_CreateBVectors, ST_GetRotationRateOfChange, and trajectory sampling in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const int SweepSampleBudget = 1_000;

    private sealed record SweepPathPiece(BSplineCurve Curve, bool Straight, double[] Sites);

    private readonly record struct SweepFrame(Point3d Origin, Vector3d X, Vector3d Y, Vector3d Z)
    {
        public Point3d Place(Point3d point, Point3d scale) =>
            Origin.Along(X, scale.X * point.X).Along(Y, scale.Y * point.Y).Along(Z, scale.Z * point.Z);
    }

    private readonly record struct SweepFrameRate(Vector3d Origin, Vector3d X, Vector3d Y, Vector3d Z)
    {
        public Vector3d Apply(Point3d point) => Origin.Add(X.Scale(point.X)).Add(Y.Scale(point.Y)).Add(Z.Scale(point.Z));
    }

    private static SweepPathPiece[] SampleSweepPath(BSplineCurve trajectory, BSplineCurve? scale,
        BSplineCurve? normalField, int degree, double tolerance)
    {
        var groups = new List<(BSplineCurve Curve, bool Straight)>();
        var domain = new ParameterInterval(trajectory.DomainStart, trajectory.DomainEnd);
        var start = domain.Min;
        var currentStraight = false;
        for (var i = trajectory.Degree; i < trajectory.ControlPoints.Length; i++)
        {
            var lower = trajectory.Knots[i];
            var upper = trajectory.Knots[i + 1];
            if (lower == upper)
                continue;
            var piece = trajectory.Extract(new(lower, upper));
            var straight = IsStraightSweepCurve(piece);
            if (lower == domain.Min)
                currentStraight = straight;
            else
            {
                var left = trajectory.EvaluateWithDerivative(lower, SplineKnotSide.Left);
                var right = trajectory.EvaluateWithDerivative(lower, SplineKnotSide.Right);
                if (left.Point.OffsetFrom(right.Point).Length > LoftModelTolerance ||
                    SweepUnit(left.Derivative).Subtract(SweepUnit(right.Derivative)).Length > LoftModelTolerance)
                    throw new ArgumentException("The sweep trajectory needs a continuous tangent direction.", nameof(trajectory));
                if (straight != currentStraight)
                {
                    groups.Add((trajectory.Extract(new(start, lower)), currentStraight));
                    start = lower;
                    currentStraight = straight;
                }
            }
        }
        groups.Add((trajectory.Extract(new(start, domain.Max)), currentStraight));
        if (trajectory.Degree == 1 && (groups.Count != 1 || !currentStraight))
            throw new ArgumentException("A degree-one sweep trajectory must form a straight line.", nameof(trajectory));

        var minimum = Math.Max(degree, scale?.ControlPoints.Length ?? 0);
        minimum = Math.Max(minimum, normalField?.ControlPoints.Length ?? 0);
        var ruled = IsRuledSweep(trajectory, scale, normalField, degree);
        var result = new SweepPathPiece[groups.Count];
        for (var i = 0; i < result.Length; i++)
        {
            var (curve, straight) = groups[i];
            var sites = GetSweepSites(curve, tolerance, ruled ? 1 : minimum);
            result[i] = new(curve, straight, sites);
        }
        return result;
    }

    private static bool IsRuledSweep(BSplineCurve path, BSplineCurve? scale, BSplineCurve? normalField, int degree) =>
        path.Degree == 1 && degree == 1 && normalField is null && (scale is null || IsStraightSweepCurve(scale));

    private static bool IsStraightSweepCurve(BSplineCurve curve)
    {
        var points = curve.ControlPoints;
        var chord = points[^1].OffsetFrom(points[0]);
        if (!chord.TryNormalizeDirection(out var direction))
            return false;
        foreach (var point in points[1..^1])
            if (direction.Cross(point.OffsetFrom(points[0])).Length > LoftModelTolerance)
                return false;
        return true;
    }

    private static double[] GetSweepSites(BSplineCurve trajectory, double tolerance, int minimum)
    {
        var chordTolerance = Math.Max(double.Epsilon, .5 * tolerance);
        var sites = new List<double>();
        var maximum = Math.Max(SweepSampleBudget, trajectory.ControlPoints.Length - trajectory.Degree);
        while (true)
        {
            sites.Clear();
            sites.Add(trajectory.DomainStart);
            for (var i = trajectory.Degree; i < trajectory.ControlPoints.Length && sites.Count <= maximum + 1; i++)
            {
                var start = trajectory.Knots[i];
                var end = trajectory.Knots[i + 1];
                if (start < end)
                    SampleSweepSpan(trajectory.Extract(new(start, end)), chordTolerance, maximum, sites);
            }
            if (sites.Count <= maximum + 1 && sites[^1] == trajectory.DomainEnd)
                break;
            chordTolerance *= 10;
            if (!double.IsFinite(chordTolerance))
                throw new ArithmeticException("The trajectory sweep needs too many section sites.");
        }
        var intervals = sites.Count - 1;
        if (intervals >= minimum)
            return sites.ToArray();
        var subdivide = (minimum - intervals) / intervals + 2;
        if ((long)intervals * subdivide >= Array.MaxLength)
            throw new ArithmeticException("The sweep section site count exceeds the supported array size.");
        var refined = new double[intervals * subdivide + 1];
        refined[0] = sites[0];
        for (var i = 0; i < intervals; i++)
        {
            var step = (sites[i + 1] - sites[i]) / subdivide;
            for (var j = 1; j < subdivide; j++)
                refined[i * subdivide + j] = sites[i] + j * step;
            refined[(i + 1) * subdivide] = sites[i + 1];
        }
        ValidateGridParameters(refined, nameof(trajectory));
        return refined;
    }

    private static void SampleSweepSpan(BSplineCurve span, double tolerance, int maximum, List<double> sites)
    {
        if (sites.Count > maximum + 1)
            return;
        var points = span.ControlPoints;
        var chord = points[^1].OffsetFrom(points[0]);
        var hasDirection = chord.TryNormalizeDirection(out var direction);
        var flat = true;
        foreach (var point in points[1..^1])
        {
            var offset = point.OffsetFrom(points[0]);
            if ((hasDirection ? direction.Cross(offset).Length : offset.Length) > tolerance)
            {
                flat = false;
                break;
            }
        }
        if (flat)
        {
            sites.Add(span.DomainEnd);
            return;
        }
        var midpoint = span.DomainStart + .5 * (span.DomainEnd - span.DomainStart);
        if (!(span.DomainStart < midpoint && midpoint < span.DomainEnd))
            throw new ArithmeticException("The curve's sweep samples cannot be separated.");
        var (left, right) = span.Split(midpoint);
        SampleSweepSpan(left, tolerance, maximum, sites);
        SampleSweepSpan(right, tolerance, maximum, sites);
    }

    private sealed class SweepFrameSequence
    {
        private readonly double[] _sites;
        private readonly SweepFrame[] _frames;

        public SweepFrameSequence(double[] sites, SweepFrame[] frames)
        {
            _sites = sites;
            _frames = frames;
        }

        public SweepFrame At(double parameter) => _frames[Array.BinarySearch(_sites, parameter)];

        public Vector3d Difference(double parameter)
        {
            var i = Array.BinarySearch(_sites, parameter);
            var previous = Math.Max(i - 1, 0);
            var next = Math.Min(i + 1, _sites.Length - 1);
            return _frames[next].Z.Subtract(_frames[previous].Z).Divide(_sites[next] - _sites[previous]);
        }
    }

    private static SweepFrameSequence BuildSweepFrames(BSplineCurve trajectory, SweepPathPiece[] pieces, SurfaceSweepOptions options,
        bool placedTransport, bool upright)
    {
        var sites = new List<double> { trajectory.DomainStart };
        foreach (var piece in pieces)
        {
            var count = placedTransport ? piece.Sites.Length : piece.Sites.Length - 1;
            var divisions = upright || piece.Straight || count > 500 ? 1 : count > 200 ? 2 : count > 100 ? 3 : count > 50 ? 4 : 5;
            for (var i = 1; i < piece.Sites.Length; i++)
            {
                var step = (piece.Sites[i] - piece.Sites[i - 1]) / divisions;
                for (var j = 1; j < divisions; j++)
                {
                    var parameter = piece.Sites[i - 1] + j * step;
                    if (sites[^1] < parameter && parameter < piece.Sites[i])
                        sites.Add(parameter);
                }
                sites.Add(piece.Sites[i]);
            }
        }

        var frames = new SweepFrame[sites.Count];
        var z = options.InitialNormal ?? default;
        for (var i = 0; i < frames.Length; i++)
        {
            var (point, tangent) = trajectory.EvaluateWithDerivative(sites[i], placedTransport ? SplineKnotSide.Left : SplineKnotSide.Right);
            var x = SweepUnit(tangent);
            if (i == 0 && options.InitialNormal is null)
            {
                z = x.Cross(new(0, 1, 0));
                if (z.Length < 1e-12)
                    z = x.Cross(new(0, 0, 1));
            }
            if (options.NormalField is { } field)
                z = field.Evaluate(sites[i]).OffsetFrom(default);
            if (upright)
                z = GetUprightSweepNormal(x, z);
            var y = SweepUnit(SweepUnit(z).Cross(x));
            z = x.Cross(y);
            frames[i] = new(point, x, y, z);
        }
        if (options.NormalField is null && frames[0].Origin.OffsetFrom(frames[^1].Origin).Length <= LoftModelTolerance &&
            frames[0].X.Subtract(frames[^1].X).Length <= LoftModelTolerance &&
            frames[0].Z.Subtract(frames[^1].Z).Length > LoftModelTolerance)
        {
            if (placedTransport)
                DistributeSweepFrameClosure(frames, sites);
            else
                MatchSweepFrameEnds(frames);
        }
        return new(sites.ToArray(), frames);
    }

    private static void WriteSweepPlacements(SweepPathPiece[] pieces, SweepFrameSequence frames, Span<Transform3d> placements)
    {
        var middle = pieces.Sum(piece => piece.Sites.Length) / 2;
        var index = 0;
        while (middle >= pieces[index].Sites.Length)
            middle -= pieces[index++].Sites.Length;
        placements[0] = ToTransform(frames.At(pieces[0].Sites[0]));
        placements[1] = ToTransform(frames.At(pieces[index].Sites[middle]));
        placements[2] = ToTransform(frames.At(pieces[^1].Sites[^1]));

        static Transform3d ToTransform(SweepFrame frame) => new(frame.Origin, frame.X, frame.Y, frame.Z);
    }

    internal static Vector3d GetUprightSweepNormal(Vector3d unitTangent, Vector3d unitUp)
    {
        var projected = unitUp.Subtract(unitTangent.Scale(unitUp.Dot(unitTangent)));
        if (!(projected.Length > 1e-3) || !projected.TryNormalizeDirection(out var normal))
            throw new NotSupportedException("An upright sweep cannot run along its up direction.");
        return normal;
    }

    private static void DistributeSweepFrameClosure(SweepFrame[] frames, List<double> sites)
    {
        var first = frames[0];
        var last = frames[^1];
        var angle = Math.Atan2(last.Z.Cross(first.Z).Dot(last.X), last.Z.Dot(first.Z));
        for (var i = 1; i < frames.Length - 1; i++)
        {
            var frame = frames[i];
            var turn = angle * ((sites[i] - sites[0]) / (sites[^1] - sites[0]));
            var (sin, cos) = Math.SinCos(turn);
            var z = SweepUnit(frame.Z.Scale(cos).Add(frame.X.Cross(frame.Z).Scale(sin)));
            frames[i] = frame with { Y = z.Cross(frame.X), Z = z };
        }
        frames[^1] = last with { Y = first.Z.Cross(last.X), Z = first.Z };
    }

    private static void MatchSweepFrameEnds(SweepFrame[] frames)
    {
        frames[^1] = frames[^1] with { Z = frames[0].Z, Y = frames[0].Z.Cross(frames[^1].X) };
        for (var i = frames.Length - 2; i > 0; i--)
        {
            var x = frames[i].X;
            var projected = frames[i + 1].Z.Subtract(x.Scale(frames[i + 1].Z.Dot(x)));
            var z = SweepUnit(frames[i].Z.Add(SweepUnit(projected)));
            frames[i] = frames[i] with { Z = z, Y = z.Cross(x) };
        }
    }

    private static SweepFrameRate SweepRate(BSplineCurve path, double parameter, SweepFrame frame,
        SweepFrameSequence frames, BSplineCurve? scale, BSplineCurve? normalField, SplineKnotSide side)
    {
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        path.EvaluateDerivatives(parameter, derivatives, side);
        var (velocity, acceleration) = (derivatives[0], derivatives[1]);
        var dx = acceleration.Subtract(frame.X.Scale(frame.X.Dot(acceleration))).Divide(velocity.Length);
        var dz = frames.Difference(parameter);
        if (normalField is not null)
        {
            var (point, df) = normalField.EvaluateWithDerivative(parameter, side);
            var f = point.OffsetFrom(default);
            var dot = f.Dot(frame.X);
            var projected = f.Subtract(frame.X.Scale(dot));
            var dp = df.Subtract(dx.Scale(dot)).Subtract(frame.X.Scale(df.Dot(frame.X) + f.Dot(dx)));
            dz = dp.Subtract(frame.Z.Scale(frame.Z.Dot(dp))).Divide(projected.Length);
        }
        var dy = dz.Cross(frame.X).Add(frame.Z.Cross(dx));
        var (factor, change) = scale is null ? (new Point3d(1, 1, 1), default(Vector3d)) :
            scale.EvaluateWithDerivative(parameter, side);
        return new(velocity, dx.Scale(factor.X).Add(frame.X.Scale(change.X)),
            dy.Scale(factor.Y).Add(frame.Y.Scale(change.Y)), dz.Scale(factor.Z).Add(frame.Z.Scale(change.Z)));
    }

    private static Vector3d SweepUnit(Vector3d vector) => vector.TryNormalizeDirection(out var unit) ? unit :
        throw new ArithmeticException("A sweep tangent or normal cannot define a frame.");
}
