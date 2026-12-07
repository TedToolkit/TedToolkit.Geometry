using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

public static partial class SketchConstraintSolver
{
    private static ImmutableArray<SketchArc2d> PrepareArcs(ImmutableArray<SketchArc2d> arcs,
        ReadOnlySpan<ArcConstraint2d> constraints, ReadOnlySpan<SketchPoint2d> points, CancellationToken cancellationToken,
        out bool[]? fixedPoints)
    {
        fixedPoints = null;
        foreach (var arc in arcs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)arc.Center >= (uint)points.Length || (uint)arc.Start >= (uint)points.Length ||
                (uint)arc.End >= (uint)points.Length || arc.Center == arc.Start || arc.Center == arc.End || arc.Start == arc.End)
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.Arcs), "An arc needs three distinct point indices.");

            if (arc.IsFixed)
            {
                fixedPoints ??= new bool[points.Length];
                fixedPoints[arc.Center] = true;
                fixedPoints[arc.Start] = true;
                fixedPoints[arc.End] = true;
            }
        }

        ImmutableArray<SketchArc2d>.Builder? prepared = null;
        foreach (var dimension in constraints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)dimension.Arc >= (uint)arcs.Length)
                throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.ArcConstraints), "A dimension refers to an unknown arc.");

            switch (dimension.Kind)
            {
                case ArcConstraintKind.Radius:
                case ArcConstraintKind.Diameter:
                case ArcConstraintKind.Length:
                    if (!(dimension.Value >= 0 && dimension.Value <= MaximumCoordinate))
                        throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.ArcConstraints), "The dimension is outside the supported range.");
                    break;
                case ArcConstraintKind.Sweep:
                    var magnitude = Math.Abs(dimension.Value);
                    if (!(magnitude > ResidualTolerance && magnitude < Math.Tau - ResidualTolerance))
                        throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.ArcConstraints), "A driving sweep must be nonzero and less than one turn.");

                    var arc = prepared is null ? arcs[dimension.Arc] : prepared[dimension.Arc];
                    var reversed = dimension.Value < 0;
                    if (arc.IsReversed != reversed)
                    {
                        prepared ??= arcs.ToBuilder();
                        prepared[dimension.Arc] = arc with { Start = arc.End, End = arc.Start, IsReversed = reversed };
                    }

                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(SketchSolveRequest2d.ArcConstraints), "The arc dimension kind is unsupported.");
            }
        }

        return prepared?.ToImmutable() ?? arcs;
    }

    private readonly record struct ArcEquation(BoundPoint Center, BoundPoint Start, BoundPoint End,
        ArcConstraintKind? Kind, double Target, double SweepScale)
    {
        public double Evaluate(double[] values, ComponentJacobian? jacobian, int row)
        {
            var center = Center.At(values);
            var start = Start.At(values).OffsetFrom(center);
            var end = End.At(values).OffsetFrom(center);
            var radius = start.Length;
            var endRadius = end.Length;
            var radial = radius > 0 ? start * (1 / radius) : default;
            double residual;
            Vector2d first;
            Vector2d second = default;
            switch (Kind)
            {
                case null:
                    residual = endRadius - radius;
                    first = -radial;
                    second = endRadius > 0 ? end * (1 / endRadius) : default;
                    break;
                case ArcConstraintKind.Radius:
                    residual = radius - Target;
                    first = radial;
                    break;
                case ArcConstraintKind.Diameter:
                    residual = 2 * radius - Target;
                    first = radial * 2;
                    break;
                case ArcConstraintKind.Sweep:
                    var sweep = SketchArc2d.CounterclockwiseSweep(start, end);
                    residual = SweepScale * sweep - Math.Abs(SweepScale) * Target;
                    first = SketchAngles2d.Gradient(start) * -SweepScale;
                    second = SketchAngles2d.Gradient(end) * SweepScale;
                    break;
                default:
                    var unsignedSweep = SketchArc2d.LengthSweep(SketchArc2d.CounterclockwiseSweep(start, end));
                    residual = radius * unsignedSweep - Target;
                    first = radial * unsignedSweep - SketchAngles2d.Gradient(start) * radius;
                    second = SketchAngles2d.Gradient(end) * radius;
                    break;
            }

            if (jacobian is not null)
            {
                Start.AddDerivative(jacobian, row, first);
                End.AddDerivative(jacobian, row, second);
                Center.AddDerivative(jacobian, row, -first - second);
            }

            return residual;
        }
    }

    // Adapted from SolidCraft sketch/solver.rs, chord_arcs and lift_arc_centres.
    private static bool LiftArcCenters(ReadOnlySpan<ArcEquation> arcs, ReadOnlySpan<ArcConstraint2d> dimensions,
        double[] pose, bool forRank, bool[]? derivedArcs = null)
    {
        const double ChordTolerance = 1e-9;
        const double LiftFraction = 1e-3;
        if (dimensions.IsEmpty)
            return false;

        var sized = new bool[arcs.Length];
        foreach (var dimension in dimensions)
        {
            if (derivedArcs?[dimension.Arc] == true || dimension.Kind is not (ArcConstraintKind.Radius or ArcConstraintKind.Diameter))
                continue;

            var arc = arcs[dimension.Arc];
            var radius = arc.Start.At(pose).DistanceTo(arc.Center.At(pose));
            var target = dimension.Kind == ArcConstraintKind.Diameter ? dimension.Value / 2 : dimension.Value;
            if (forRank || Math.Abs(radius - target) > 1e-6 * Math.Max(1, radius))
                sized[dimension.Arc] = true;
        }

        var lifts = new Dictionary<BoundPoint, List<ArcCenterLift>>();
        for (var index = 0; index < arcs.Length; index++)
        {
            var arc = arcs[index];
            if (!sized[index] || !arc.Center.CanMove)
                continue;

            var center = arc.Center.At(pose);
            var start = arc.Start.At(pose);
            var end = arc.End.At(pose);
            var chord = end.OffsetFrom(start);
            var offset = center.OffsetFrom(start);
            var radius = offset.Length;
            if (!chord.TryUnitize(out var along) || Math.Abs(offset.Cross(along)) > ChordTolerance * radius)
                continue;

            var fraction = offset.Dot(along) / chord.Length;
            if (!(fraction > 0 && fraction < 1))
                continue;

            var sweep = SketchArc2d.CounterclockwiseSweep(-offset, end.OffsetFrom(center));
            var material = offset + (-offset).Rotate(sweep * 0.5);
            var normal = SketchAngles2d.Perpendicular(along);
            if (along.Cross(material) >= 0)
                normal = -normal;

            // Exact coordinate ties can move the chord as the center moves.
            var movable = new Vector2d(
                normal.X * RelativeMotion(arc.Center.X, arc.Start.X, arc.End.X, fraction),
                normal.Y * RelativeMotion(arc.Center.Y, arc.Start.Y, arc.End.Y, fraction));
            if (movable.IsNearZero())
                continue;

            if (!lifts.TryGetValue(arc.Center, out var group))
                lifts.Add(arc.Center, group = []);
            group.Add(new(movable, radius * LiftFraction));
        }

        foreach (var (center, group) in lifts)
            center.Offset(pose, SelectArcCenterLift(group));

        return lifts.Count > 0;

        static double RelativeMotion(SolveCoordinate center, SolveCoordinate start, SolveCoordinate end, double fraction)
        {
            if (center.Column < 0)
                return 0;

            return (start.Column == center.Column ? 0 : 1 - fraction) + (end.Column == center.Column ? 0 : fraction);
        }
    }

    private readonly record struct ArcCenterLift(Vector2d Normal, double Size);

    private static Vector2d SelectArcCenterLift(List<ArcCenterLift> lifts)
    {
        const double MinimumClearance = 1e-2;
        var sum = default(Vector2d);
        var largest = 0d;
        foreach (var lift in lifts)
        {
            sum += lift.Normal * lift.Size;
            largest = Math.Max(largest, lift.Size);
        }

        if (lifts.Count == 1 || Clearance(sum) >= MinimumClearance)
            return sum;

        var best = default(Vector2d);
        var bestClearance = -1d;
        foreach (var lift in lifts)
            Consider(lift.Normal * lift.Size);

        if (bestClearance >= MinimumClearance)
            return best;

        // At the maximin direction either one clearance peaks or two clearances coincide.
        foreach (var lift in lifts)
            if (lift.Normal.TryUnitize(out var normal))
                Consider(normal * largest);

        for (var first = 0; first < lifts.Count; first++)
        {
            var a = lifts[first].Normal * (1 / lifts[first].Size);
            for (var second = first + 1; second < lifts.Count; second++)
            {
                var b = lifts[second].Normal * (1 / lifts[second].Size);
                ConsiderBisector(a - b);
                ConsiderBisector(a + b);
            }
        }

        return best.Dot(lifts[0].Normal) < 0 ? -best : best;

        void ConsiderBisector(Vector2d normal)
        {
            if (SketchAngles2d.Perpendicular(normal).TryUnitize(out var unit))
                Consider(unit * largest);
        }

        void Consider(Vector2d candidate)
        {
            var clearance = Clearance(candidate);
            if (clearance > bestClearance)
            {
                best = candidate;
                bestClearance = clearance;
            }
        }

        double Clearance(Vector2d shift)
        {
            var minimum = double.PositiveInfinity;
            foreach (var lift in lifts)
                minimum = Math.Min(minimum, Math.Abs(shift.Dot(lift.Normal)) / lift.Size);

            return minimum;
        }
    }
}
