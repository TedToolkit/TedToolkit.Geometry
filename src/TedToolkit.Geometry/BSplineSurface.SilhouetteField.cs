// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular normal/view equation and tangent in intersect/surface_silhouette.rs.

namespace TedToolkit.Geometry;

/// <summary>The local viewing-normal equation and its regular level-set tangent.</summary>
/// <param name="Point">The model-space surface point.</param>
/// <param name="Normal">The oriented unit surface normal.</param>
/// <param name="Value">The dot product of the unit normal and unit view vector.</param>
/// <param name="Gradient">The partials of the value in the original UV coordinates.</param>
/// <param name="ParameterTangent">The tangent in UV per unit spatial length, or zero at a stationary value.</param>
/// <param name="Tangent">The unit spatial tangent, or zero at a stationary value.</param>
public readonly record struct SurfaceSilhouetteField(Point3d Point, Vector3d Normal, double Value, Vector2d Gradient,
    Vector2d ParameterTangent, Vector3d Tangent);

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates the silhouette equation and its first partials on a regular spline span.</summary>
    /// <param name="u">The U coordinate in the active domain.</param>
    /// <param name="v">The V coordinate in the active domain.</param>
    /// <param name="projection">The parallel direction, or the perspective eye from which the view vector is measured.</param>
    /// <param name="field">The equation value, partials, and tangent on success.</param>
    /// <param name="sideU">The side to evaluate at an interior U knot.</param>
    /// <param name="sideV">The side to evaluate at an interior V knot.</param>
    /// <returns>True when the view and normal are defined and the result fits double precision.</returns>
    /// <remarks>A regular silhouette point has zero value and nonzero gradient.
    /// The perspective view vector points from the eye to the evaluated surface point.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or knot side is invalid.</exception>
    public bool TryEvaluateSilhouetteField(double u, double v, PlaneProjection3d projection, out SurfaceSilhouetteField field,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        ValidateDerivativeLocation(u, v, sideU, sideV);
        field = default;
        if (projection.Kind is not (PlaneProjection3d.ProjectionKind.Parallel or PlaneProjection3d.ProjectionKind.Perspective))
            return false;

        try
        {
            var surface = EvaluateJet(u, v, sideU, sideV);
            var tangentU = ScaledVector3d.From(surface.DerivativeU);
            var tangentV = ScaledVector3d.From(surface.DerivativeV);
            if (!ScaledSurfaceNormal.TryCreate(tangentU, tangentV, ScaledVector3d.From(surface.DerivativeUU),
                    ScaledVector3d.From(surface.DerivativeUV), ScaledVector3d.From(surface.DerivativeVV), out var normal))
                return false;
            var perspective = projection.Kind == PlaneProjection3d.ProjectionKind.Perspective;
            var view = perspective ? surface.Position.OffsetFrom(projection.Auxiliary.AsPoint()) : projection.Axis;
            if (!view.IsFinite || view == default)
                return false;
            var scaledView = ScaledVector3d.From(view);
            var viewLength = scaledView.Length;
            var direction = scaledView.Scale(ScaledNumber.From(1).Divide(viewLength));
            var value = normal.Normal.Dot(direction);

            var gu = Differentiate(normal.U, tangentU);
            var gv = Differentiate(normal.V, tangentV);
            var gradient = new Vector2d(gu.ToDouble(), gv.ToDouble());
            if (!double.IsFinite(gradient.X) || !double.IsFinite(gradient.Y))
                return false;
            var lifted = tangentU.Scale(gv).Subtract(tangentV.Scale(gu));
            var speed = lifted.Length;
            var uvTangent = speed.IsZero ? default : new Vector2d(gv.Divide(speed).ToDouble(), -gu.Divide(speed).ToDouble());
            if (!double.IsFinite(uvTangent.X) || !double.IsFinite(uvTangent.Y))
                return false;
            field = new(surface.Position, normal.Normal.ToVector(), value.ToDouble(), gradient, uvTangent,
                speed.IsZero ? default : lifted.Unit(speed));
            return true;

            ScaledNumber Differentiate(ScaledVector3d normalDerivative, ScaledVector3d surfaceDerivative)
            {
                var term = normalDerivative.Dot(direction);
                if (perspective)
                    term = term.Add(normal.Normal.Dot(surfaceDerivative).Subtract(value.Multiply(direction.Dot(surfaceDerivative))).Divide(viewLength));
                return term;
            }
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private List<Point2d> CollectSilhouetteSeeds((ParameterInterval Interval, int Span)[] uSpans,
        (ParameterInterval Interval, int Span)[] vSpans, Vector3d view, int capacity, CancellationToken cancellationToken)
    {
        const int maximumCells = 24;
        const int divisions = 8;
        const double zero = 1e-12;
        var seeds = new List<Point2d>(capacity);
        var haveSeed = new HashSet<Point2d>();
        var cells = uSpans.Length * vSpans.Length;
        var selected = Math.Min(cells, maximumCells);
        for (var index = 0; index < selected && seeds.Count < capacity; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cell = selected == 1 ? 0 : index * (cells - 1) / (selected - 1);
            var u = uSpans[cell / vSpans.Length].Interval;
            var v = vSpans[cell % vSpans.Length].Interval;
            var box = new Bounds2d(u, v);
            ReadLine(box.Min, new(box.Max.X, box.Min.Y), box);
            ReadLine(new(box.Min.X, v.Midpoint), new(box.Max.X, v.Midpoint), box);
            ReadLine(new(box.Min.X, box.Max.Y), box.Max, box);
            ReadLine(box.Min, new(box.Min.X, box.Max.Y), box);
            ReadLine(new(u.Midpoint, box.Min.Y), new(u.Midpoint, box.Max.Y), box);
            ReadLine(new(box.Max.X, box.Min.Y), box.Max, box);
        }
        return seeds;

        void ReadLine(Point2d start, Point2d end, Bounds2d box)
        {
            if (seeds.Count == capacity)
                return;
            var previous = ReadValue(start, box);
            var low = start;
            for (var step = 1; step <= divisions && seeds.Count < capacity; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var high = Interpolate(start, end, step / (double)divisions);
                var next = ReadValue(high, box);
                if (double.IsFinite(previous) && double.IsFinite(next))
                {
                    if (Math.Abs(previous) <= zero && Math.Abs(next) > zero)
                        Add(low);
                    else if (Math.Abs(next) <= zero && Math.Abs(previous) > zero)
                        Add(high);
                    else if (Math.Abs(previous) > zero && Math.Abs(next) > zero && (previous < 0) != (next < 0))
                        Refine(low, high, previous < 0, box);
                }
                low = high;
                previous = next;
            }
        }

        void Refine(Point2d low, Point2d high, bool negative, Bounds2d box)
        {
            for (var step = 0; step < 48; step++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var middle = Interpolate(low, high, .5);
                var value = ReadValue(middle, box);
                if (!double.IsFinite(value))
                    return;
                if (Math.Abs(value) <= zero || middle == low || middle == high)
                {
                    Add(middle);
                    return;
                }
                if ((value < 0) == negative)
                    low = middle;
                else
                    high = middle;
            }
            Add(Interpolate(low, high, .5));
        }

        double ReadValue(Point2d uv, Bounds2d box) => ReadSilhouetteValue(uv, box, view, perspective: false);

        void Add(Point2d uv)
        {
            if (haveSeed.Add(uv))
                seeds.Add(uv);
        }

        static Point2d Interpolate(Point2d a, Point2d b, double t) =>
            new(double.Lerp(a.X, b.X, t), double.Lerp(a.Y, b.Y, t));
    }

    private double ReadSilhouetteValue(Point2d uv, Bounds2d box, Vector3d view, bool perspective)
    {
        try
        {
            var sideU = uv.X == box.Max.X ? SplineKnotSide.Left : SplineKnotSide.Right;
            var sideV = uv.Y == box.Max.Y ? SplineKnotSide.Left : SplineKnotSide.Right;
            var (point, du, dv) = EvaluateWithDerivatives(uv.X, uv.Y, sideU, sideV);
            if (perspective && !point.OffsetFrom(view.AsPoint()).TryNormalizeDirection(out view))
                return double.NaN;
            return du.TryNormalizeDirection(out var u) && dv.TryNormalizeDirection(out var v) &&
                u.Cross(v).TryNormalizeDirection(out var normal) ? normal.Dot(view) : double.NaN;
        }
        catch (ArithmeticException)
        {
            return double.NaN;
        }
    }
}
