// Adapts RotationalSweepGeometry::vertex_sweep_higher in SolidCore. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Finds the circular orbit of a vertex revolved about an axis.</summary>
    /// <param name="vertex">The vertex in this snapshot.</param>
    /// <param name="axis">A finite point and nonzero direction defining the rotation axis.</param>
    /// <param name="angleRadians">The signed angle in radians, up to one full turn in either direction.</param>
    /// <param name="orbit">The circular arc following the sweep from the vertex on success.</param>
    /// <param name="modelTolerance">The nonnegative finite distance for axis incidence. Null uses the body tolerance.</param>
    /// <returns>True when the point traces a representable arc of positive radius and angle.</returns>
    /// <remarks>The axis test uses the greater of the requested tolerance and the vertex tolerance.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The vertex, axis, angle, or tolerance is invalid.</exception>
    public bool TryRevolveVertex(BrepVertexId vertex, Line3d axis, double angleRadians, out CircularArc3d orbit,
        double? modelTolerance = null)
    {
        if ((uint)vertex.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        var direction = SweepPathQueries.ReadRotationAxis(axis, angleRadians);
        var tolerance = modelTolerance ?? Tolerance;
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(modelTolerance));
        var source = _vertices[vertex.Index];
        return TryBuildVertexOrbit(source.Point, axis, direction, Math.Abs(angleRadians), Math.Max(tolerance, source.Tolerance), out orbit);
    }

    private static bool TryBuildVertexOrbit(Point3d point, Line3d axis, Vector3d direction, double angle, double tolerance,
        out CircularArc3d orbit)
    {
        orbit = default;
        if (!(angle > 0))
            return false;
        var offset = point.OffsetFrom(axis.Origin);
        var axial = offset.Dot(direction);
        var center = axis.Origin.Along(direction, axial);
        var radial = offset.Subtract(direction.Scale(axial));
        if (!center.IsFinite || !radial.TryGetLengthAndDirection(out var radius, out var x) ||
            radius < tolerance || !double.IsFinite(radius) ||
            !Frame3d.TryCreate(center, x, direction.Cross(x), out var frame))
            return false;
        orbit = new(new(frame, radius), 0, angle);
        return true;
    }
}
