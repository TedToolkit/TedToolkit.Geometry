using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

internal static class CoordinateConversion
{
    internal static ImmutableArray<Coordinate3> Write(ReadOnlySpan<Point3d> points)
    {
        var result = ImmutableArray.CreateBuilder<Coordinate3>(points.Length);
        foreach (var point in points)
            result.Add(Write(point));
        return result.MoveToImmutable();
    }

    internal static Point3d[] Read(ImmutableArray<Coordinate3> points) => points.Select(Read).ToArray();

    internal static ImmutableArray<HomogeneousCoordinate3> Write(ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        var result = ImmutableArray.CreateBuilder<HomogeneousCoordinate3>(controls.Length);
        foreach (var control in controls)
            result.Add(new(Write(control.Numerator), control.Weight));
        return result.MoveToImmutable();
    }

    internal static HomogeneousPoint3d[] Read(ImmutableArray<HomogeneousCoordinate3> controls) =>
        controls.Select(control => new HomogeneousPoint3d(ReadVector(control.Numerator), control.Weight)).ToArray();

    internal static Coordinate3 Write(Point3d value) => new(value.X, value.Y, value.Z);
    internal static Coordinate3 Write(Vector3d value) => new(value.X, value.Y, value.Z);
    internal static FrameRecord Write(Frame3d value) => new(Write(value.Origin), Write(value.XAxis), Write(value.YAxis));
    internal static Point3d Read(Coordinate3 value) => new(value.X, value.Y, value.Z);
    internal static Vector3d ReadVector(Coordinate3 value) => new(value.X, value.Y, value.Z);

    internal static Frame3d ReadFrame(FrameRecord value)
    {
        if (!Frame3d.TryReadOrthonormalAxes(Read(value.Origin), ReadVector(value.XAxis), ReadVector(value.YAxis), out var frame))
            throw new ArgumentException("A surface frame requires orthonormal axes.", nameof(value));
        return frame;
    }

    internal static Frame3d ReadFrame(Coordinate3 origin, Coordinate3 xAxis, Coordinate3 yAxis)
    {
        if (!Frame3d.TryCreate(Read(origin), ReadVector(xAxis), ReadVector(yAxis), out var frame))
            throw new ArgumentException("Invalid geometry frame.");
        return frame;
    }
}
