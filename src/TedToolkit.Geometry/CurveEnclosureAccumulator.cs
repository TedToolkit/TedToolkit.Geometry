namespace TedToolkit.Geometry;

internal sealed class CurveEnclosureAccumulator(PseudoBox3d? basis = null)
{
    private bool _initialized;
    public Bounds3d AxisAligned { get; private set; }
    public PseudoBox3d Oriented { get; private set; } = basis ?? PseudoBox3d.Empty;
    public PolarBox3d TangentDirections { get; private set; }

    public void Include(ReadOnlySpan<Point3d> points)
    {
        if (!_initialized && basis is null && Direction(points[0], points[^1], out var axis))
        {
            Direction(points[0], points[1], out var reference);
            Oriented = MakeBasis(axis, reference);
        }
        foreach (var point in points)
            IncludePosition(point);
        for (var i = 1; i < points.Length; i++)
            if (Direction(points[i - 1], points[i], out var unit))
                TangentDirections = TangentDirections.Include(unit);
    }

    public void IncludePosition(Point3d point)
    {
        if (!point.IsFinite || !Oriented.TryInvertAbsolute(point, out var local))
            throw new ArithmeticException("An enclosure coordinate exceeds the finite range.");
        AxisAligned = _initialized ? AxisAligned.Include(point) : new(point);
        Oriented = Oriented.WithIntervals(_initialized ? Oriented.Intervals.Include(local) : new(local));
        _initialized = true;
    }

    public void IncludeTangent(Vector3d tangent)
    {
        if (tangent.TryNormalizeDirection(out var unit))
            TangentDirections = TangentDirections.Include(unit);
    }

    internal static PseudoBox3d MakeBasis(Vector3d axis, Vector3d reference)
    {
        if (!Frame3d.TryCreateAxes(axis, reference, out var x, out var y, out var z) ||
            !PseudoBox3d.Empty.TryWithBasis(x, y, z, out var box))
            throw new ArithmeticException("The enclosure basis cannot be represented.");
        return box;
    }

    private static bool Direction(Point3d start, Point3d end, out Vector3d direction)
    {
        var delta = end.OffsetFrom(start);
        if (!delta.IsFinite)
            delta = new(end.X * .5 - start.X * .5, end.Y * .5 - start.Y * .5, end.Z * .5 - start.Z * .5);
        return delta.TryNormalizeDirection(out direction);
    }
}
