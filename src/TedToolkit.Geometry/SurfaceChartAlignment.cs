// Adapts the quarter grid, frame alignment and tube alignment in SolidCore's eval/form.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A named face and the rectangle it occupies in its original analytic chart.</summary>
public readonly partial record struct AnalyticFaceChart(IBrepFaceLabel Label, Bounds2d Domain);

/// <summary>A circular edge and the indices of the faces that use it.</summary>
public readonly record struct SharedCircularEdge(Circle3d Circle, IReadOnlyList<int> Faces);

/// <summary>Aligns analytic face charts and circles for shared rational quarter arcs.</summary>
public static partial class SurfaceChartAlignment
{
    private const double AngularTolerance = 1e-9;

    /// <summary>Measures an analytic face rectangle from its directed spatial loops.</summary>
    /// <returns>True when a rectangle was found. Its label and domain can be passed to <see cref="Align"/>.</returns>
    /// <exception cref="ArgumentException">The loops, edge ranges, or tolerance are invalid.</exception>
    /// <exception cref="NotSupportedException">The label supplies no supported analytic chart.</exception>
    /// <exception cref="ArithmeticException">The boundary crosses an indeterminate pole or winds through a cone apex.</exception>
    public static bool TryMeasureChart(IBrepFaceLabel label, IReadOnlyList<IReadOnlyList<SurfaceBoundaryEdge>> loops,
        double tolerance, out AnalyticFaceChart face)
    {
        if (SurfaceBoundaryExtent.TryMeasure(label, loops, tolerance, out var domain))
        {
            face = new(label, domain);
            return true;
        }
        face = default;
        return false;
    }

    /// <summary>Counts the quarter arcs a face needs in its sweep, or in a torus's tube.</summary>
    /// <returns>The count for a supported single-turn range, or null when no such grid applies.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonfinite or negative.</exception>
    public static int? GetQuarterCount(AnalyticFaceChart face, double tolerance = 0, bool alongTube = false)
    {
        ValidateTolerance(tolerance);
        return alongTube ? CountTubeQuarters(face, tolerance) : CountSweepQuarters(face, 0, tolerance);
    }

    /// <summary>Obtains the sweep frame for a round face or a placed spline-profile revolution.</summary>
    /// <returns>False for an unsupported label, an axial profile or a collapsed placed frame.</returns>
    public static bool TryGetFrame(IBrepFaceLabel label, out Frame3d frame)
    {
        switch (label)
        {
            case CylinderFaceLabel cylinder: frame = cylinder.Frame; return true;
            case ConeFaceLabel cone: frame = cone.Frame; return true;
            case SphereFaceLabel sphere: frame = sphere.Frame; return true;
            case TorusFaceLabel torus: frame = torus.Frame; return true;
            case RevolutionFaceLabel revolution:
                return TryReadRevolutionFrame(revolution.Revolution, out frame);
            default:
                frame = default;
                return false;
        }
    }

    /// <summary>Relabels a circle in the first matching face's quarter-arc chart.</summary>
    /// <param name="circle">The circle in its original frame.</param>
    /// <param name="faces">Possible supports in priority order within each kind of match.</param>
    /// <param name="tolerance">The finite nonnegative distance allowed between associated centers or radii.</param>
    /// <param name="aligned">The same circle with its X axis on the matched grid.</param>
    /// <param name="angleShift">The offset to add to both original angles in radians.</param>
    /// <returns>True when the circle matches a face's sweep axis or a torus tube. Sweep axes take precedence.</returns>
    public static bool TryAlignCircle(Circle3d circle, IReadOnlyList<AnalyticFaceChart> faces, double tolerance,
        out Circle3d aligned, out double angleShift)
    {
        ArgumentNullException.ThrowIfNull(faces);
        ValidateTolerance(tolerance);
        foreach (var face in faces)
            if (TryGetFrame(face.Label, out var frame) && TryAlignOnFrame(circle, frame, tolerance, out aligned, out angleShift))
                return true;
        foreach (var face in faces)
            if (face.Label is TorusFaceLabel torus && TryAlignOnTube(circle, torus, tolerance, out aligned, out angleShift))
                return true;
        aligned = circle;
        angleShift = 0;
        return false;
    }

    private static bool TryAlignOnFrame(Circle3d circle, Frame3d frame, double tolerance, out Circle3d aligned, out double shift)
    {
        aligned = circle;
        shift = 0;
        var normal = circle.Frame.ZAxis;
        var axis = frame.ZAxis;
        var offset = circle.Center.OffsetFrom(frame.Origin);
        return circle.Radius > 0 && RejectAxis(offset, axis).Length <= tolerance &&
            Math.Abs(Math.Abs(normal.Dot(axis)) - 1) <= AngularTolerance &&
            TryRelabel(circle, frame.XAxis, out aligned, out shift);
    }

    private static bool TryAlignOnTube(Circle3d circle, TorusFaceLabel torus, double tolerance, out Circle3d aligned, out double shift)
    {
        aligned = circle;
        shift = 0;
        var axis = torus.Frame.ZAxis;
        var normal = circle.Frame.ZAxis;
        var offset = circle.Center.OffsetFrom(torus.Frame.Origin);
        if (!(circle.Radius > 0) || !RejectAxis(offset, axis).TryNormalizeDirection(out var radial) ||
            !(offset.Subtract(radial.Scale(torus.MajorRadius)).Length <= tolerance &&
              Math.Abs(circle.Radius - torus.MinorRadius) <= tolerance &&
              Math.Abs(normal.Dot(axis)) <= AngularTolerance && Math.Abs(normal.Dot(radial)) <= AngularTolerance))
            return false;
        var (sine, cosine) = PlanarConic.SinCos(torus.TubeStartRadians);
        return TryRelabel(circle, radial.Scale(cosine).Add(axis.Scale(sine)), out aligned, out shift);
    }

    private static bool TryRelabel(Circle3d circle, Vector3d reference, out Circle3d aligned, out double shift)
    {
        aligned = circle;
        shift = 0;
        var normal = circle.Frame.ZAxis;
        if (!RejectAxis(reference, normal).TryNormalizeDirection(out var x))
            return false;
        var y = normal.Cross(x);
        if (!Frame3d.TryReadOrthonormalAxes(circle.Center, x, y, out var frame))
            return false;
        shift = Math.Atan2(circle.Frame.XAxis.Dot(y), circle.Frame.XAxis.Dot(x));
        aligned = new(frame, circle.Radius);
        return true;
    }

    private static bool? TubeSharesGrid(Circle3d circle, Frame3d frame, TorusFaceLabel torus, double tolerance)
    {
        if (!TryAlignOnFrame(circle, frame, tolerance, out var a, out _) ||
            !TryAlignOnTube(circle, torus, tolerance, out var b, out _))
            return null;
        var shift = Math.Atan2(a.Frame.XAxis.Dot(b.Frame.YAxis), a.Frame.XAxis.Dot(b.Frame.XAxis));
        return Math.Abs(shift - Math.Round(shift / ConicSplineForm.QuarterTurn) * ConicSplineForm.QuarterTurn) <= AngularTolerance;
    }

    private static int? CountSweepQuarters(AnalyticFaceChart face, double shift, double tolerance)
    {
        var radius = face.Label switch
        {
            CylinderFaceLabel cylinder => Math.Abs(cylinder.Radius),
            ConeFaceLabel cone => SurfaceSplineForm.WidestConeRadius(cone.RadiusAtOrigin, Math.Tan(cone.HalfAngleRadians), face.Domain.V),
            SphereFaceLabel sphere => Math.Abs(sphere.Radius),
            TorusFaceLabel torus => Math.Abs(torus.MajorRadius) + Math.Abs(torus.MinorRadius),
            _ => double.NaN,
        };
        return double.IsNaN(radius) ? null : CountQuarters(face.Domain.Min.X - shift, face.Domain.Max.X - shift, radius, tolerance);
    }

    private static int? CountTubeQuarters(AnalyticFaceChart face, double tolerance)
    {
        if (face.Label is not TorusFaceLabel torus)
            return null;
        var start = face.Domain.Min.Y;
        var end = face.Domain.Height >= SurfaceSplineForm.WholeTurn && face.Domain.Height <= SurfaceSplineForm.MaximumSingleTurn
            ? start + Math.Tau : face.Domain.Max.Y;
        return CountQuarters(start, end, Math.Abs(torus.MinorRadius), tolerance);
    }

    private static int? CountQuarters(double start, double end, double radius, double tolerance)
    {
        if (!(end > start && end - start <= SurfaceSplineForm.MaximumSingleTurn))
            return null;
        var (_, count) = SurfaceSplineForm.GetAngularGrid(start, end, SurfaceSplineForm.Reach(tolerance, radius));
        return count <= 5 ? (int)count : null;
    }

    private static AnalyticFaceChart TurnSweep(AnalyticFaceChart face, double angle)
    {
        if (angle == 0 || !TryGetFrame(face.Label, out var frame))
            return face;
        var (sine, cosine) = PlanarConic.SinCos(angle);
        var normal = frame.ZAxis;
        var x = frame.XAxis.Scale(cosine).Add(normal.Cross(frame.XAxis).Scale(sine));
        if (!Frame3d.TryReadOrthonormalAxes(frame.Origin, x, normal.Cross(x), out var rephased))
            throw new ArithmeticException("The face frame could not be rotated.");
        var label = face.Label switch
        {
            CylinderFaceLabel cylinder => cylinder with { Frame = rephased },
            ConeFaceLabel cone => cone with { Frame = rephased },
            SphereFaceLabel sphere => sphere with { Frame = rephased },
            TorusFaceLabel torus => torus with { Frame = rephased },
            _ => face.Label,
        };
        return new(label, new(face.Domain.Min.X - angle, face.Domain.Min.Y, face.Domain.Max.X - angle, face.Domain.Max.Y));
    }

    private static TorusFaceLabel TurnTube(TorusFaceLabel torus, double angle)
    {
        var phase = torus.TubeStartRadians + angle;
        return torus with { TubeStartRadians = Math.Abs(phase) > Math.Tau ? phase % Math.Tau : phase };
    }

    internal static bool TryReadRevolutionFrame(PlacedRevolutionSurface3d revolution, out Frame3d frame)
    {
        frame = default;
        var origin = revolution.AxisOrigin;
        var axis = revolution.UnitAxis;
        var placement = revolution.Placement;
        if (revolution.Profile is BSplineCurve cartesian)
        {
            foreach (var point in cartesian.ControlPoints)
                if (TryDirection(point, out frame))
                    return true;
        }
        else if (revolution.Profile is HomogeneousBSplineCurve homogeneous)
        {
            foreach (var control in homogeneous.ControlPoints)
                if (control.TryGetCartesianPoint(out var point) && TryDirection(point, out frame))
                    return true;
        }
        return false;

        bool TryDirection(Point3d point, out Frame3d result)
        {
            result = default;
            var displacement = point.OffsetFrom(origin);
            var radial = RejectAxis(displacement, axis);
            if (!(radial.Length > 1e-12 * (1 + displacement.Length)) || !radial.TryNormalizeDirection(out var x))
                return false;
            var worldX = placement.Transform(x);
            var worldY = placement.Transform(axis.Cross(x));
            return Frame3d.TryCreateFromStep(placement.Transform(origin), worldX.Cross(worldY), worldX, out result);
        }
    }

    private static Vector3d RejectAxis(Vector3d vector, Vector3d unitAxis) => vector.Subtract(unitAxis.Scale(vector.Dot(unitAxis)));

    private static void ValidateTolerance(double tolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }
}
