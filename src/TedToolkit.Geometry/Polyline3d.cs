// The per-segment parameterization follows CurveEval::leader in SolidCore's eval/curve.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents an immutable chain of straight segments. Vertex i occurs at parameter i.</summary>
public sealed partial class Polyline3d : ICurve3d
{
    private readonly Point3d[] _points;

    /// <summary>Copies the ordered vertices of a polyline, including repeated vertices.</summary>
    /// <param name="points">At least two finite vertices in traversal order.</param>
    /// <exception cref="ArgumentException">Fewer than two vertices are supplied or a vertex is nonfinite.</exception>
    public Polyline3d(ReadOnlySpan<Point3d> points)
    {
        if (points.Length < 2)
            throw new ArgumentException("A polyline needs at least two points.", nameof(points));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("Polyline points must be finite.", nameof(points));
        _points = points.ToArray();
    }

    /// <summary>Gets the vertices in order, including any duplicate closing vertex.</summary>
    public ReadOnlySpan<Point3d> Points => _points;

    /// <summary>Moves one stored vertex and preserves the polyline's vertex order.</summary>
    /// <param name="index">The zero-based vertex index.</param>
    /// <param name="position">The finite destination.</param>
    public Polyline3d WithPoint(int index, Point3d position) => new(CurveControlPolygon.Move(_points, index, position));

    /// <summary>Stretches selected vertices along the ordered polyline.</summary>
    /// <param name="selected">The zero-based vertex indices. Duplicate selections act once.</param>
    /// <param name="pivot">The reference vertex for linear falloff.</param>
    /// <param name="handle">The vertex receiving the full drag.</param>
    /// <param name="displacement">The finite movement of the handle.</param>
    /// <param name="mode">Linear falloff by polyline length or the full displacement at each selected vertex.</param>
    /// <param name="planeNormal">An optional finite nonzero normal used to project the drag into its plane.</param>
    /// <returns>A new polyline with the same vertex order.</returns>
    public Polyline3d StretchPoints(ReadOnlySpan<int> selected, int pivot, int handle, Vector3d displacement,
        CurveControlStretch mode = CurveControlStretch.Linear, Vector3d? planeNormal = null) =>
        new(CurveControlPolygon.Stretch(_points, selected, pivot, handle, displacement, mode, planeNormal));

    /// <inheritdoc />
    public double DomainStart => 0;

    /// <inheritdoc />
    public double DomainEnd => _points.Length - 1;

    /// <inheritdoc />
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var segment = GetSegment(parameter, side);
        return new LineSegment3d(_points[segment], _points[segment + 1]).Evaluate(parameter - segment);
    }

    /// <inheritdoc />
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var segment = GetSegment(parameter, side);
        var line = new LineSegment3d(_points[segment], _points[segment + 1]);
        return new(line.Evaluate(parameter - segment), line.End.OffsetFrom(line.Start), default, default(Vector3d));
    }

    /// <summary>Creates a degree-one spline with the same chain and parameterization.</summary>
    /// <returns>A spline with each interior knot at the corresponding vertex index.</returns>
    public BSplineCurve ToBSplineCurve()
    {
        var knots = new double[_points.Length + 2];
        for (var i = 1; i <= _points.Length; i++)
            knots[i] = i - 1;
        knots[^1] = DomainEnd;
        return new(1, _points, knots);
    }

    /// <summary>Moves the start of a closed polyline to an interior parameter.</summary>
    /// <param name="start">A parameter strictly between zero and the last vertex's index.</param>
    /// <returns>A degree-one spline joining the tail to the head in the original parameter units.</returns>
    /// <remarks>The original head's parameters increase by the number of segments.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The new start is outside the open domain.</exception>
    /// <exception cref="InvalidOperationException">The original endpoints have a gap outside homogeneous rounding.</exception>
    /// <exception cref="ArithmeticException">The new control net exceeds double precision.</exception>
    public BSplineCurve MoveSeam(double start) => ToBSplineCurve().MoveSeam(start);

    internal int GetSegment(double parameter, SplineKnotSide side)
    {
        if (!(DomainStart <= parameter && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));

        var vertex = (int)parameter;
        if (parameter == DomainEnd || vertex > 0 && parameter == vertex && side == SplineKnotSide.Left)
            return vertex - 1;
        return vertex;
    }
}
