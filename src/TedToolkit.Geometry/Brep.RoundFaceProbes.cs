namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>
    /// Reads the exact axial meridian of a body with complete coaxial cylinder and cone walls
    /// and circular caps. All other bodies continue through the spatial Boolean operation.
    /// </summary>
    internal Func<RoundFaceProbe, RoundFaceProbeResult>? ReadRoundFaceMeridian(CancellationToken cancellationToken)
    {
        if (!IsManifoldSolid)
            return null;
        var walls = new List<RoundProbeWall>();
        var levels = new SortedSet<double>();
        var circles = new Dictionary<BrepEdgeId, Circle3d>();
        var tolerance = Math.Min(Tolerance, 1e-8);
        if (!(tolerance > 0))
            return null;
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (ReadAxialCapPlane(face, tolerance, allowCapRoundoff: true) is { } plane)
            {
                if (face.Loops.IsEmpty || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal) ||
                    double.Hypot(normal.X, normal.Y) > 1e-12)
                    return null;
                foreach (var id in face.Loops)
                {
                    var loop = GetLoop(id);
                    if (loop.TrimCount != 1 || loop.GetTrim(0).Edge is not { } edge ||
                        !TryReadRim(edge, out var circle) || Math.Abs(circle.Center.Z - plane.Origin.Z) > tolerance)
                        return null;
                }
                continue;
            }

            // A rotational Boolean may retain the exact rational surface without an analytic label.
            if (face.Loops.Length != 1 || face.Surface.RecognizeAnalyticSupport(0) is not (CylinderSurface3d or ConeSurface3d))
                return null;
            BrepEdgeId? rim = null;
            foreach (var use in GetLoop(face.Loops[0]).Edges)
                if (TryReadRim(use.Edge, out _))
                {
                    rim = use.Edge;
                    break;
                }
            if (rim is not { } contact || ReadPeriodicBand(face, contact) is not { } band ||
                !TryReadRim(band.Bottom.Edge, out var bottom) || !TryReadRim(band.Top.Edge, out var top) ||
                !IsStraightBand(band.Surface, bottom, top))
                return null;
            if (top.Center.Z < bottom.Center.Z)
                (bottom, top) = (top, bottom);
            if (!(top.Center.Z > bottom.Center.Z))
                return null;
            walls.Add(new(bottom.Center.Z, top.Center.Z, bottom.Radius, top.Radius));
            levels.Add(bottom.Center.Z);
            levels.Add(top.Center.Z);
        }
        if (walls.Count == 0)
            return null;

        var ordinates = levels.ToArray();
        var intervals = new List<RoundProbeInterval>();
        for (var i = 1; i < ordinates.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var from = ordinates[i - 1];
            var to = ordinates[i];
            if (to - from <= tolerance)
                return null;
            var middle = Math.Clamp(from + .5 * (to - from), from, to);
            var active = walls.Where(wall => wall.From <= from && wall.To >= to).OrderBy(wall => wall.At(middle)).ToArray();
            if (active.Length == 0)
                continue;
            var previous = new RoundProbeWall(from, to, 0, 0);
            var isMaterial = active.Length % 2 != 0;
            foreach (var wall in active)
            {
                if (wall.At(from) < previous.At(from) - tolerance || wall.At(to) < previous.At(to) - tolerance)
                    return null;
                if (isMaterial)
                    intervals.Add(new(from, to, previous, wall));
                previous = wall;
                isMaterial = !isMaterial;
            }
        }
        if (intervals.Count == 0)
            return null;
        return Read;

        bool TryReadRim(BrepEdgeId id, out Circle3d circle)
        {
            if (circles.TryGetValue(id, out circle))
                return true;
            var edge = GetEdge(id);
            if (edge.StartVertex is null || edge.EndVertex != edge.StartVertex)
                return false;
            if (edge.Curve is Circle3d direct && Math.Abs(edge.Interval.Length - Math.Tau) <= 1e-12)
                circle = direct;
            else if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spline ||
                !spline.TryReadOffsetCircle(tolerance, out circle, out var sweep) || sweep != Math.Tau)
                return false;
            var roundoff = Math.ScaleB(1.0, -46);
            if (!(circle.Radius > 0 && double.IsFinite(circle.Center.Z)) ||
                double.Hypot(circle.Center.X, circle.Center.Y) > roundoff * Math.Max(1, circle.Radius) ||
                double.Hypot(circle.Frame.ZAxis.X, circle.Frame.ZAxis.Y) > roundoff)
                return false;
            circles.Add(id, circle);
            return true;
        }

        bool IsStraightBand(BSplineSurface surface, Circle3d bottom, Circle3d top)
        {
            var weights = surface.Weights;
            var controls = surface.ControlPoints;
            for (var i = 0; i < controls.Length; i += 2)
                if (!weights.IsEmpty && weights[i] != weights[i + 1] ||
                    Math.Abs(controls[i].Z - bottom.Center.Z) > tolerance ||
                    Math.Abs(controls[i + 1].Z - top.Center.Z) > tolerance)
                    return false;
            return true;
        }

        RoundFaceProbeResult Read(RoundFaceProbe probe)
        {
            var near = probe.InnerRadius ?? 0;
            var far = probe.OuterRadius;
            var low = double.PositiveInfinity;
            var high = double.NegativeInfinity;
            var radius = 0d;
            foreach (var interval in intervals)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = Math.Max(interval.From, probe.From);
                var b = Math.Min(interval.To, probe.To);
                if (a >= b || !ClipPositive(ref a, ref b, interval.Outer.At(a) - near, interval.Outer.At(b) - near) ||
                    !ClipPositive(ref a, ref b, far - interval.Inner.At(a), far - interval.Inner.At(b)))
                    continue;
                low = Math.Min(low, a);
                high = Math.Max(high, b);
                radius = Math.Max(radius, Math.Min(far, Math.Max(interval.Outer.At(a), interval.Outer.At(b))));
            }
            return low < high
                ? new(RoundFaceProbeStatus.Piece, new(-radius, -radius, low, radius, radius, high))
                : new(RoundFaceProbeStatus.Empty);
        }
    }

    private static bool ClipPositive(ref double low, ref double high, double lowValue, double highValue)
    {
        if (lowValue <= 0 && highValue <= 0)
            return false;
        if (lowValue <= 0)
            low += (high - low) * (-lowValue / (highValue - lowValue));
        else if (highValue <= 0)
            high = low + (high - low) * (lowValue / (lowValue - highValue));
        return low < high;
    }

    private readonly record struct RoundProbeWall(double From, double To, double LowerRadius, double UpperRadius)
    {
        internal double At(double z) => LowerRadius + (UpperRadius - LowerRadius) * ((z - From) / (To - From));
    }

    private readonly record struct RoundProbeInterval(double From, double To, RoundProbeWall Inner, RoundProbeWall Outer);
}
