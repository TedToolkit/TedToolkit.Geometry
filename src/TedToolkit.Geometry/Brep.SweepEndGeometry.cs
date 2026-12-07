// Adapts the same-dimension geometry of SolidCore's translational and rotational sweeps. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The curve and active interval at a swept edge's terminal position.</summary>
/// <param name="Curve">The transformed curve in the source parameterization.</param>
/// <param name="Interval">The active portion of the curve.</param>
/// <param name="Tolerance">The edge's tolerance in model units.</param>
public sealed record BrepSweptEdgeCurve(ICurve3d Curve, ParameterInterval Interval, double Tolerance);

public sealed partial class Brep
{
    private const double SweepFullTurnSlack = 1e-12 * (Math.PI / 180);

    /// <summary>Translates a vertex and retains its tolerance and attributes.</summary>
    /// <param name="vertex">The vertex in this snapshot.</param>
    /// <param name="displacement">The finite translation in model coordinates.</param>
    /// <param name="result">The translated vertex on success.</param>
    /// <returns>True when the displacement is at least twice the vertex tolerance and the result is finite.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The vertex ID or displacement is invalid.</exception>
    public bool TryTranslateVertex(BrepVertexId vertex, Vector3d displacement, out BrepVertex result)
    {
        var source = ReadSweepVertex(vertex);
        var transform = ReadSweepTranslation(displacement);
        result = default;
        var point = transform.Transform(source.Point);
        if (!(displacement.Length >= 2 * source.Tolerance) || !point.IsFinite)
            return false;
        result = source with { Point = point };
        return true;
    }

    /// <summary>Creates the segment from a source vertex to its translated position.</summary>
    /// <param name="vertex">The vertex in this snapshot.</param>
    /// <param name="displacement">The finite translation in model coordinates.</param>
    /// <param name="segment">The directed segment on success.</param>
    /// <returns>True when the translated vertex is valid and the segment has distinct endpoints.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The vertex ID or displacement is invalid.</exception>
    public bool TryTranslateVertexAsSegment(BrepVertexId vertex, Vector3d displacement, out LineSegment3d segment)
    {
        segment = default;
        if (!TryTranslateVertex(vertex, displacement, out var translated))
            return false;
        var start = _vertices[vertex.Index].Point;
        if (start == translated.Point)
            return false;
        segment = new(start, translated.Point);
        return true;
    }

    /// <summary>Moves a vertex to the terminal point of a rotation, retaining its tolerance and attributes.</summary>
    /// <param name="vertex">The vertex in this snapshot.</param>
    /// <param name="axis">A finite point and nonzero direction defining the rotation axis.</param>
    /// <param name="angleRadians">The signed rotation in radians, up to one turn in either direction.</param>
    /// <param name="result">The terminal vertex on success. A full turn returns the source vertex.</param>
    /// <returns>True for a full turn or when movement reaches the vertex tolerance and the result is finite.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The vertex ID, axis, or angle is invalid.</exception>
    public bool TryRotateVertex(BrepVertexId vertex, Line3d axis, double angleRadians, out BrepVertex result)
    {
        var source = ReadSweepVertex(vertex);
        var direction = SweepPathQueries.ReadRotationAxis(axis, angleRadians);
        var angle = Math.Abs(angleRadians);
        result = default;
        if (Math.Tau - angle < SweepFullTurnSlack)
        {
            result = source;
            return true;
        }
        var point = Transform3d.Identity.Rotate(axis.Origin, direction, angle).Transform(source.Point);
        if (!point.IsFinite || point.OffsetFrom(source.Point).Length < source.Tolerance)
            return false;
        result = source with { Point = point };
        return true;
    }

    /// <summary>Translates the active curve of an edge in its existing parameterization.</summary>
    /// <param name="edge">The edge in this snapshot.</param>
    /// <param name="displacement">The finite translation in model coordinates.</param>
    /// <param name="result">The translated curve, interval, and edge tolerance on success.</param>
    /// <returns>True when the edge curve is available and the translation reaches twice the edge tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID or displacement is invalid.</exception>
    public bool TryTranslateEdge(BrepEdgeId edge, Vector3d displacement, [NotNullWhen(true)] out BrepSweptEdgeCurve? result)
    {
        var source = RequireEdgeForQuery(edge);
        var transform = ReadSweepTranslation(displacement);
        result = null;
        return displacement.Length >= 2 * source.Tolerance &&
            TryMapSweptEdge(source, transform, source.Tolerance, out result);
    }

    /// <summary>Rotates the active curve of an edge in its existing parameterization.</summary>
    /// <param name="edge">The edge in this snapshot.</param>
    /// <param name="axis">A finite point and nonzero direction defining the rotation axis.</param>
    /// <param name="angleRadians">The signed rotation in radians, up to one turn in either direction.</param>
    /// <param name="result">The terminal curve, interval, and tolerance on success.</param>
    /// <returns>True when the edge curve can be carried to its terminal position.</returns>
    /// <remarks>An axial edge or a full turn retains the original position and uses at least the body tolerance.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, axis, or angle is invalid.</exception>
    public bool TryRotateEdge(BrepEdgeId edge, Line3d axis, double angleRadians, [NotNullWhen(true)] out BrepSweptEdgeCurve? result)
    {
        var source = RequireEdgeForQuery(edge);
        var direction = SweepPathQueries.ReadRotationAxis(axis, angleRadians);
        var angle = Math.Abs(angleRadians);
        result = null;
        if (source.StartVertex is not { } start || source.EndVertex is not { } end || source.Curve is null)
            return false;
        try
        {
            var tolerance = Math.Max(Tolerance, source.Tolerance);
            var onAxis = false;
            if (GetVertex(start).Point.OffsetFrom(axis.Origin).Cross(direction).Length < tolerance &&
                GetVertex(end).Point.OffsetFrom(axis.Origin).Cross(direction).Length < tolerance &&
                BrepCurveGeometry.ReadExactAffineSpline(source.Curve, source.Interval) is { } spline)
            {
                onAxis = spline.TryReadOffsetLine(tolerance / 1000, out _);
                if (!onAxis)
                {
                    var frame = Frame3d.FromPlane(direction, 0).Translate(axis.Origin.OffsetFrom(default));
                    var radial = ProjectSweepProfileToRadius(spline, frame);
                    var contacts = radial.SolvePoint(default, new(CurvePointQuery.Intersect, tolerance));
                    if (contacts is [{ IsRange: true } range])
                    {
                        onAxis = range.Parameters.Min <= spline.DomainStart && range.Parameters.Max >= spline.DomainEnd;
                        if (!onAxis)
                            return false;
                    }
                }
            }
            if (onAxis || angle == Math.Tau)
                return TryMapSweptEdge(source, Transform3d.Identity, tolerance, out result);
            return TryMapSweptEdge(source, Transform3d.Identity.Rotate(axis.Origin, direction, angle), source.Tolerance, out result);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    /// <summary>Translates a face's support and retains its modeled UV chart.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="displacement">The finite translation in model coordinates.</param>
    /// <param name="support">The translated support on success.</param>
    /// <returns>True when the displacement reaches twice the body tolerance and the support is representable.</returns>
    /// <remarks>The body tolerance supplies the face sweep threshold. The returned support has no trim topology.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or displacement is invalid.</exception>
    public bool TryTranslateFaceSupport(BrepFaceId face, Vector3d displacement, [NotNullWhen(true)] out BrepFaceSurface3d? support)
    {
        var source = RequireFaceForQuery(face);
        var transform = ReadSweepTranslation(displacement);
        support = null;
        return displacement.Length >= 2 * Tolerance && TryMapSweptFace(source, transform, out support);
    }

    /// <summary>Rotates a face's support and retains its modeled UV chart.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="axis">A finite point and nonzero direction defining the rotation axis.</param>
    /// <param name="angleRadians">The signed rotation in radians, up to one turn in either direction.</param>
    /// <param name="support">The terminal support on success.</param>
    /// <returns>True when a terminal support is required and representable. A full turn needs no separate support.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID, axis, or angle is invalid.</exception>
    public bool TryRotateFaceSupport(BrepFaceId face, Line3d axis, double angleRadians, [NotNullWhen(true)] out BrepFaceSurface3d? support)
    {
        var source = RequireFaceForQuery(face);
        var direction = SweepPathQueries.ReadRotationAxis(axis, angleRadians);
        var angle = Math.Abs(angleRadians);
        support = null;
        return Math.Tau - angle >= SweepFullTurnSlack &&
            TryMapSweptFace(source, Transform3d.Identity.Rotate(axis.Origin, direction, angle), out support);
    }

    private BrepVertex ReadSweepVertex(BrepVertexId vertex)
    {
        if ((uint)vertex.Index >= (uint)_vertices.Length)
            throw new ArgumentOutOfRangeException(nameof(vertex));
        return _vertices[vertex.Index];
    }

    private static Transform3d ReadSweepTranslation(Vector3d displacement) => displacement.IsFinite
        ? Transform3d.CreateTranslation(displacement) : throw new ArgumentOutOfRangeException(nameof(displacement));

    private static bool TryMapSweptEdge(BrepEdge source, Transform3d transform, double tolerance,
        [NotNullWhen(true)] out BrepSweptEdgeCurve? result)
    {
        result = null;
        var interval = source.Interval;
        if (source.Curve is not { } curve || !interval.IsBounded || !(interval.Length > 0) ||
            interval.Min < curve.DomainStart || interval.Max > curve.DomainEnd || !transform.Origin.IsFinite)
            return false;
        try
        {
            curve = curve switch
            {
                BSplineCurve spline => spline.Extract(interval),
                HomogeneousBSplineCurve homogeneous => homogeneous.Extract(interval),
                _ => curve,
            };
            result = new(transform == Transform3d.Identity ? curve : MapCurve(curve, transform), interval, tolerance);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryMapSweptFace(BrepFace source, Transform3d transform, [NotNullWhen(true)] out BrepFaceSurface3d? support)
    {
        support = null;
        if (!transform.Origin.IsFinite)
            return false;
        try
        {
            support = new(transform == Transform3d.Identity ? source : MapFace(source, transform, reverse: false));
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }
}
