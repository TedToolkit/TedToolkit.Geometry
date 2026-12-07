// Adapts the analytic surface forms in SolidCore's eval/form.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>An exact spline support for a named analytic surface and its modeled rectangle.</summary>
public sealed partial class SurfaceSplineForm
{
    internal const double WholeTurn = Math.Tau * (1 - ConicSplineForm.TurnSlack);
    internal const double MaximumSingleTurn = Math.Tau * (1 + ConicSplineForm.TurnSlack);
    private const int MaximumWoundQuarters = 256;
    private readonly AngularAxis? _u;
    private readonly AngularAxis? _v;

    private SurfaceSplineForm(IBrepFaceLabel label, Bounds2d analyticDomain, BSplineSurface spline, Bounds2d splineDomain,
        AngularAxis? u, AngularAxis? v)
    {
        AnalyticChart = new(label, analyticDomain);
        Spline = spline;
        ModeledDomain = splineDomain;
        _u = u;
        _v = v;
    }

    /// <summary>Gets the named analytic geometry and its original frame.</summary>
    public IBrepFaceLabel Label => AnalyticChart.Label;

    /// <summary>Gets the original requested rectangle, in radians on angular axes.</summary>
    public AnalyticFaceChart AnalyticChart { get; }

    /// <summary>Gets the exact rational tensor-product support.</summary>
    public BSplineSurface Spline { get; }

    /// <summary>Gets the modeled rectangle in spline coordinates.</summary>
    public Bounds2d ModeledDomain { get; }

    internal bool HasQuarterGridU => _u is { UsesQuarterGrid: true };

    /// <summary>Creates the form on the label's quarter arcs for a cylinder, cone, sphere, torus, or placed revolution.</summary>
    /// <param name="label">The analytic face definition.</param>
    /// <param name="domain">The modeled rectangle in radians along each angular direction and original coordinates along any linear or spline-profile direction.</param>
    /// <param name="tolerance">The finite nonnegative model distance used to snap angular support boundaries to quarter lines.</param>
    /// <returns>The spline and its modeled rectangle. Whole turns start at a quarter boundary and span four spline units.</returns>
    /// <remarks>A revolution face requires a finite Cartesian net with positive degrees and weights of one nonzero sign.</remarks>
    /// <exception cref="ArgumentException">The surface or requested domain is invalid or unsupported.</exception>
    /// <exception cref="ArithmeticException">The support or its domain exceeds double precision.</exception>
    public static SurfaceSplineForm Create(IBrepFaceLabel label, Bounds2d domain, double tolerance = 0) =>
        Build(label, domain, tolerance, ArcLayout.QuarterGrid);

    /// <summary>Creates the form with partial angular ranges distributed over equal rational arcs starting near the modeled bounds.</summary>
    /// <param name="label">A cylinder, cone, sphere, or torus face definition.</param>
    /// <param name="domain">The modeled rectangle in the analytic chart.</param>
    /// <param name="tolerance">The finite nonnegative distance allowed beyond the modeled ends.</param>
    /// <returns>A support that remains open on partial angular ranges, with full-turn axes and spherical latitude on quarter arcs.</returns>
    /// <exception cref="ArgumentException">The surface or requested domain is invalid or unsupported.</exception>
    /// <exception cref="ArithmeticException">The support or its domain exceeds double precision.</exception>
    public static SurfaceSplineForm CreateOnOwnArcs(IBrepFaceLabel label, Bounds2d domain, double tolerance = 0) =>
        Build(label, domain, tolerance, ArcLayout.OwnArcs);

    internal static SurfaceSplineForm CreateWithAuthoredSeam(IBrepFaceLabel label, Bounds2d domain) =>
        Build(label, domain, 0, ArcLayout.AuthoredSeam);

    /// <summary>Creates a cylindrical or conical form spanning more than one turn on the unwrapped quarter arcs.</summary>
    /// <param name="label">A cylinder or cone face definition.</param>
    /// <param name="domain">The modeled height and angular rectangle. Up to 256 U quarters are supported.</param>
    /// <param name="tolerance">The finite nonnegative distance used to snap the angular support boundaries.</param>
    /// <exception cref="ArgumentException">The surface, domain, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The support or its domain exceeds double precision.</exception>
    public static SurfaceSplineForm CreateWound(IBrepFaceLabel label, Bounds2d domain, double tolerance = 0) =>
        Build(label, domain, tolerance, ArcLayout.Wound);

    /// <summary>Maps a finite point in the analytic chart to the spline chart.</summary>
    /// <remarks>Angular parameters are confined to the spline support and wrap on whole-turn axes. Linear heights retain their units.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">Either coordinate is nonfinite.</exception>
    public Point2d ToSplineParameters(Point2d parameters)
    {
        RequireFinite(parameters);
        return new(_u?.Map(parameters.X) ?? parameters.X, _v?.Map(parameters.Y) ?? parameters.Y);
    }

    /// <summary>Maps spline coordinates in the support to the analytic chart.</summary>
    /// <remarks>On a whole turn, the resulting angles are on the selected chart starting at its quarter boundary.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">Either coordinate is outside the inclusive spline support.</exception>
    public Point2d ToAnalyticParameters(Point2d parameters)
    {
        RequireFinite(parameters);
        if (parameters.X < Spline.DomainU.Start || parameters.X > Spline.DomainU.End ||
            parameters.Y < Spline.DomainV.Start || parameters.Y > Spline.DomainV.End)
            throw new ArgumentOutOfRangeException(nameof(parameters));
        return new(_u?.Invert(parameters.X) ?? parameters.X, _v?.Invert(parameters.Y) ?? parameters.Y);
    }

    /// <summary>Extracts a spatial edge at fixed U with its exact V-direction parameter curve.</summary>
    /// <param name="u">The fixed U coordinate in the modeled rectangle.</param>
    /// <param name="interval">The positive V interval in the modeled rectangle, or null for the entire modeled V range.</param>
    /// <returns>The spatial spline and straight UV trim with the same parameter domain and direction.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The fixed coordinate or interval is outside the modeled rectangle.</exception>
    public (BSplineCurve Curve, BSplineCurve2d Trim) CreateIsoTrimAtU(double u, ParameterInterval? interval = null) =>
        CreateIsoTrim(u, interval, fixedU: true);

    /// <summary>Extracts a spatial edge at fixed V with its exact U-direction parameter curve.</summary>
    /// <param name="v">The fixed V coordinate in the modeled rectangle.</param>
    /// <param name="interval">The positive U interval in the modeled rectangle, or null for the entire modeled U range.</param>
    /// <returns>The spatial spline and straight UV trim with the same parameter domain and direction.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The fixed coordinate or interval is outside the modeled rectangle.</exception>
    public (BSplineCurve Curve, BSplineCurve2d Trim) CreateIsoTrimAtV(double v, ParameterInterval? interval = null) =>
        CreateIsoTrim(v, interval, fixedU: false);

    private (BSplineCurve Curve, BSplineCurve2d Trim) CreateIsoTrim(double coordinate, ParameterInterval? interval, bool fixedU)
    {
        var fixedDomain = fixedU ? ModeledDomain.U : ModeledDomain.V;
        var varying = fixedU ? ModeledDomain.V : ModeledDomain.U;
        var bounds = interval ?? varying;
        if (!(fixedDomain.Min <= coordinate && coordinate <= fixedDomain.Max))
            throw new ArgumentOutOfRangeException(nameof(coordinate));
        if (!(varying.Min <= bounds.Min && bounds.Min < bounds.Max && bounds.Max <= varying.Max))
            throw new ArgumentOutOfRangeException(nameof(interval));
        Point2d start = fixedU ? new(coordinate, bounds.Min) : new(bounds.Min, coordinate);
        Point2d end = fixedU ? new(coordinate, bounds.Max) : new(bounds.Max, coordinate);
        var curve = fixedU ? Spline.CreateIsoCurveAtU(coordinate, bounds) : Spline.CreateIsoCurveAtV(coordinate, bounds);
        return (curve, new(1, [start, end], [bounds.Min, bounds.Min, bounds.Max, bounds.Max]));
    }

    private static void RequireFinite(Point2d parameters)
    {
        if (!double.IsFinite(parameters.X) || !double.IsFinite(parameters.Y))
            throw new ArgumentOutOfRangeException(nameof(parameters));
    }

    private static SurfaceSplineForm Build(IBrepFaceLabel label, Bounds2d domain, double tolerance, ArcLayout layout)
    {
        ArgumentNullException.ThrowIfNull(label);
        ValidateDomain(domain, tolerance);
        if (label is RevolutionFaceLabel revolution && layout == ArcLayout.QuarterGrid)
            return BuildRevolutionFace(revolution, domain, tolerance);
        if (layout == ArcLayout.Wound &&
            (label is not (CylinderFaceLabel or ConeFaceLabel) || domain.Width <= MaximumSingleTurn))
            throw new ArgumentException("A wound form requires a cylinder or cone spanning more than one turn.", nameof(domain));

        var (frame, profile, outerRadius, meridian) = label switch
        {
            CylinderFaceLabel cylinder when IsPositive(cylinder.Radius) =>
                (cylinder.Frame, LinearProfile(domain.V, cylinder.Radius, 0), cylinder.Radius, (AngularAxis?)null),
            ConeFaceLabel cone when cone.RadiusAtOrigin >= 0 && double.IsFinite(cone.RadiusAtOrigin)
                                    && Math.Abs(cone.HalfAngleRadians) < Math.PI / 2 => ConeProfile(cone, domain.V),
            SphereFaceLabel sphere when IsPositive(sphere.Radius) =>
                CircularProfile(sphere.Frame, domain.V, 0, sphere.Radius, 0, tolerance, ArcLayout.QuarterGrid, periodic: false),
            TorusFaceLabel torus when IsPositive(torus.MinorRadius) && Math.Abs(torus.TubeStartRadians) <= Math.Tau &&
                                      (layout == ArcLayout.AuthoredSeam ? double.IsFinite(torus.MajorRadius) : IsPositive(torus.MajorRadius)) =>
                CircularProfile(torus.Frame, domain.V, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians,
                    tolerance, layout, periodic: true),
            _ => throw new ArgumentException("A valid cylindrical, conical, spherical, or toroidal label is required.", nameof(label)),
        };
        var (ring, ringMap) = MakeAngularAxis(domain.U, Reach(tolerance, outerRadius), layout, periodic: true);
        var (points, weights) = TensorProduct(frame, ring, profile);
        var spline = new BSplineSurface(2, profile.Degree, points, ring.Knots, profile.Knots, weights);
        return new(label, domain, spline, new(ringMap.Modeled, meridian?.Modeled ?? domain.V), ringMap, meridian);
    }

    private static void ValidateDomain(Bounds2d domain, double tolerance)
    {
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain), "The analytic chart requires finite positive ranges.");
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }

    private static bool IsPositive(double value) => value > 0 && double.IsFinite(value);

    private static (Frame3d Frame, HomogeneousBSplineCurve Profile, double OuterRadius, AngularAxis? Meridian)
        ConeProfile(ConeFaceLabel cone, ParameterInterval height)
    {
        var slope = Math.Tan(cone.HalfAngleRadians);
        var radius = WidestConeRadius(cone.RadiusAtOrigin, slope, height);
        return (cone.Frame, LinearProfile(height, cone.RadiusAtOrigin, slope), radius, null);
    }

    private static HomogeneousBSplineCurve LinearProfile(ParameterInterval height, double radius, double slope) =>
        new(1, [new(new(radius + height.Min * slope, height.Min, 0), 1), new(new(radius + height.Max * slope, height.Max, 0), 1)],
            [height.Min, height.Min, height.Max, height.Max]);

    private static (Frame3d Frame, HomogeneousBSplineCurve Profile, double OuterRadius, AngularAxis? Meridian)
        CircularProfile(Frame3d frame, ParameterInterval angles, double center, double radius, double phase,
            double tolerance, ArcLayout layout, bool periodic)
    {
        var (curve, map) = MakeAngularAxis(angles, Reach(tolerance, radius), layout, periodic);
        var (sine, cosine) = PlanarConic.SinCos(phase);
        var placement = new Transform3d(new(center, 0, 0), new(radius * cosine, radius * sine, 0),
            new(-radius * sine, radius * cosine, 0), new(0, 0, 1));
        return (frame, curve.TransformAffine(placement), Math.Abs(center) + radius, map);
    }

    internal static double WidestConeRadius(double radiusAtOrigin, double slope, ParameterInterval height) =>
        Math.Max(Math.Abs(radiusAtOrigin + height.Min * slope), Math.Abs(radiusAtOrigin + height.Max * slope));

    internal static double Reach(double tolerance, double radius) => IsPositive(radius) ? tolerance / radius : 0;

    private static (Point3d[] Points, double[] Weights) TensorProduct(Frame3d frame,
        HomogeneousBSplineCurve ring, HomogeneousBSplineCurve profile)
    {
        var points = new Point3d[ring.ControlPoints.Length * profile.ControlPoints.Length];
        var weights = new double[points.Length];
        var index = 0;
        var z = frame.ZAxis;
        foreach (var u in ring.ControlPoints)
        {
            var direction = frame.XAxis.Scale(u.Numerator.X / u.Weight).Add(frame.YAxis.Scale(u.Numerator.Y / u.Weight));
            foreach (var v in profile.ControlPoints)
            {
                var point = frame.Origin.Along(direction, v.Numerator.X / v.Weight).Along(z, v.Numerator.Y / v.Weight);
                if (!point.IsFinite)
                    throw new ArithmeticException("An analytic surface control exceeds the finite range.");
                points[index] = point;
                weights[index++] = u.Weight * v.Weight;
            }
        }
        return (points, weights);
    }

    private static (HomogeneousBSplineCurve Curve, AngularAxis Map) MakeAngularAxis(ParameterInterval angles,
        double reach, ArcLayout layout, bool periodic)
    {
        if (layout != ArcLayout.Wound && angles.Length > MaximumSingleTurn)
            throw new ArgumentOutOfRangeException(nameof(angles), "The angular range exceeds one turn.");
        if (layout == ArcLayout.AuthoredSeam || (layout == ArcLayout.OwnArcs && angles.Length < WholeTurn))
        {
            var padding = layout == ArcLayout.AuthoredSeam ? 0 : Math.Min(reach, .25 * (WholeTurn - angles.Length));
            var start = angles.Min - padding;
            var span = angles.Max + padding - start;
            var arcCount = (int)Math.Max(1, Math.Ceiling(span / ConicSplineForm.QuarterTurn - ConicSplineForm.TurnSlack));
            var map = new AngularAxis(new(0, arcCount), start, span / arcCount, false, false, default);
            return (CreateEqualArcs(start, map.Step, arcCount), map.On(angles));
        }

        var fullTurn = layout != ArcLayout.Wound && periodic && angles.Length >= WholeTurn;
        var (first, needed) = GetAngularGrid(angles.Min, angles.Max, reach);
        var count = fullTurn ? 4 : needed;
        if (count > (layout == ArcLayout.Wound ? MaximumWoundQuarters : 5))
            throw new ArgumentOutOfRangeException(nameof(angles), "The angular range exceeds the supported quarter count.");
        var support = new ParameterInterval(first, first + count);
        var axis = new AngularAxis(support, 0, ConicSplineForm.QuarterTurn, true, fullTurn, support);
        return (ConicSplineForm.CreateUnitQuarterArcs(first, (int)count), fullTurn ? axis : axis.On(angles));
    }

    internal static (double First, double Count) GetAngularGrid(double start, double end, double reach)
    {
        var first = ConicSplineForm.QuarterAtAngle(Snap(start, reach));
        var last = Snap(end, reach) / ConicSplineForm.QuarterTurn;
        return (first, Math.Max(1, Math.Ceiling(last - ConicSplineForm.QuarterSlack) - first));
    }

    private static double Snap(double angle, double reach)
    {
        var quarter = Math.Round(angle / ConicSplineForm.QuarterTurn, MidpointRounding.AwayFromZero) * ConicSplineForm.QuarterTurn;
        return Math.Abs(angle - quarter) <= reach ? quarter : angle;
    }

    private static HomogeneousBSplineCurve CreateEqualArcs(double start, double step, int count)
    {
        var controls = new HomogeneousPoint3d[2 * count + 1];
        var knots = new double[2 * count + 4];
        controls[0] = Point(start, 1);
        var weight = Math.Cos(step / 2);
        for (var i = 0; i < count; i++)
        {
            controls[2 * i + 1] = Point(start + (i + .5) * step, weight);
            controls[2 * i + 2] = Point(start + (i + 1) * step, 1);
            knots[2 * i + 3] = knots[2 * i + 4] = i + 1;
        }
        knots[^1] = count;
        return new(2, controls, knots);

        static HomogeneousPoint3d Point(double angle, double weight)
        {
            var (sine, cosine) = PlanarConic.SinCos(angle);
            return new(new(cosine, sine, 0), weight);
        }
    }

    private enum ArcLayout { QuarterGrid, OwnArcs, Wound, AuthoredSeam }

    private readonly record struct AngularAxis(ParameterInterval Support, double FirstAngle, double Step,
        bool UsesQuarterGrid, bool IsPeriodic, ParameterInterval Modeled)
    {
        public AngularAxis On(ParameterInterval angles)
        {
            var start = Map(angles.Min);
            var end = Map(angles.Max);
            if (!(start < end))
                throw new ArithmeticException("The modeled angular interval collapses in the spline chart.");
            return this with { Modeled = new(start, end) };
        }

        public double Map(double angle)
        {
            if (!UsesQuarterGrid)
            {
                var quarter = Math.Clamp(Math.Floor((angle - FirstAngle) / Step), 0, Support.Max - 1);
                var relative = Math.Clamp(angle - FirstAngle - quarter * Step, 0, Step);
                return quarter + .5 * (1 + Math.Tan(.5 * relative - .25 * Step) / Math.Tan(.25 * Step));
            }

            var parameter = ConicSplineForm.ParameterAtAngle(angle);
            if (IsPeriodic && (parameter < Support.Min || parameter > Support.Max))
                parameter = Support.Min + ((parameter - Support.Min) % 4 + 4) % 4;
            return Math.Clamp(parameter, Support.Min, Support.Max);
        }

        public double Invert(double parameter)
        {
            if (UsesQuarterGrid)
                return ConicSplineForm.AngleAtParameter(parameter);

            var quarter = Math.Floor(parameter);
            var local = 2 * (Math.Atan((2 * (parameter - quarter) - 1) * Math.Tan(.25 * Step)) + .25 * Step);
            return FirstAngle + quarter * Step + local;
        }
    }
}
