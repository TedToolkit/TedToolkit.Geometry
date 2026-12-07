// Uses the exact plane intersection of the tangent extrusion in SolidCore's ring removal.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryPrepareExtrudedRing(Brep body, List<RingRail> rails, RingSide[] sides, double tolerance,
        RingSideEdit[] edits, out BrepEdge sharp)
    {
        sharp = default;
        var planeIndex = 0;
        if (!AffineSurfaceChart.TryCreate(sides[0].Face.Surface, out var plane))
        {
            planeIndex = 1;
            if (!AffineSurfaceChart.TryCreate(sides[1].Face.Surface, out plane))
                return false;
        }
        if (sides[planeIndex].Seam.HasValue)
            return false;

        var wallIndex = 1 - planeIndex;
        var wall = sides[wallIndex];
        var a = AtFraction(wall.Rim.ParameterCurve, 0);
        var b = AtFraction(wall.Rim.ParameterCurve, 1);
        var original = wall.Face.Surface;
        var originalBounds = original.ActiveSurfaceBounds;
        var deltaU = (b.X - a.X) / originalBounds.Width;
        var deltaV = (b.Y - a.Y) / originalBounds.Height;
        var swapped = Math.Abs(deltaV) > Math.Abs(deltaU);
        var surface = swapped ? original.SwapUV() : original;
        var bounds = surface.ActiveSurfaceBounds;
        var sweep = swapped ? deltaV : deltaU;
        if (Math.Abs(Math.Abs(sweep) - 1) > 1e-12 ||
            !TryReadExtrusionRate(surface, tolerance, out var rate))
            return false;
        var normal = plane.Frame.ZAxis;
        var normalRate = rate.Dot(normal);
        if (!(Math.Abs(normalRate) > AngularRoundoff * rate.Length))
            return false;

        var station = bounds.V.Min;
        var profile = surface.CreateIsoCurveAtV(station, bounds.U);
        if (profile.Evaluate(profile.DomainStart).OffsetFrom(profile.Evaluate(profile.DomainEnd)).Length > tolerance)
            return false;
        var points = profile.ControlPoints.ToArray();
        var across = ParameterInterval.Empty;
        for (var i = 0; i < points.Length; i++)
        {
            var offset = StationOffset(points[i]);
            points[i] = points[i].Along(rate, offset);
            across = across.Include(station + offset);
        }
        var section = new BSplineCurve(profile.Degree, points, profile.Knots, profile.Weights);
        var trim = CreateExtrusionSectionTrim(profile, SectionStation, swapped);
        if (sweep < 0)
        {
            section = section.Reverse();
            trim = trim.Reverse();
        }
        var sharpInterval = new ParameterInterval(section.DomainStart, section.DomainEnd);
        sharp = new(section, sharpInterval, rails[0].Vertex, rails[0].Vertex);
        var planeEdge = body.GetEdge(rails[planeIndex].Use.Edge);
        var wallEdge = body.GetEdge(rails[wallIndex].Use.Edge);
        var planeArea = SamplePlaneArea(planeEdge, plane.Frame);
        var sectionArea = SamplePlaneArea(sharp, plane.Frame);
        if (!(Math.Abs(planeArea) > tolerance * tolerance && Math.Abs(sectionArea) > tolerance * tolerance))
            return false;
        var reversePlane = Math.Sign(planeArea) != Math.Sign(sectionArea);

        // The restored edge should stay in the vicinity of the two contact rails.
        var width = 0d;
        var excursion = 0d;
        foreach (var fraction in RingSamples)
        {
            var onWall = wallEdge.Curve.Evaluate(wallEdge.Interval.Evaluate(fraction));
            var onPlane = planeEdge.Curve.Evaluate(planeEdge.Interval.Evaluate(reversePlane ? 1 - fraction : fraction));
            var onSection = section.Evaluate(sharpInterval.Evaluate(fraction));
            width = Math.Max(width, onWall.OffsetFrom(onPlane).Length);
            excursion = Math.Max(excursion, Math.Max(onSection.OffsetFrom(onWall).Length, onSection.OffsetFrom(onPlane).Length));
        }
        if (!(width > tolerance && excursion <= 6 * width))
            return false;

        var continued = surface.ExtendToParameter(across.Min, SurfaceParameterAxis.V)
            .ExtendToParameter(across.Max, SurfaceParameterAxis.V);
        var seamPoint = AtFraction(trim, 0);
        var sharpV = swapped ? seamPoint.X : seamPoint.Y;
        if (!TryContinueRingSide(body, wall, rails[wallIndex], sharp, false, continued, swapped,
                sharpV, trim, tolerance, out var wallEdit) ||
            !TryMakePlanarRingSide(body, sides[planeIndex].Face, rails[planeIndex], sharp, reversePlane,
                tolerance, out var planeEdit))
            return false;
        edits[wallIndex] = wallEdit;
        edits[planeIndex] = planeEdit;
        return true;

        double StationOffset(Point3d point) => -point.OffsetFrom(plane.Frame.Origin).Dot(normal) / normalRate;
        double SectionStation(Point3d point) => station + StationOffset(point);
    }

    private static bool TryReadExtrusionRate(BSplineSurface surface, double tolerance, out Vector3d rate)
    {
        rate = default;
        var bounds = surface.ActiveSurfaceBounds;
        var first = surface.Evaluate(bounds.U.Min, bounds.V.Min);
        var last = surface.Evaluate(bounds.U.Min, bounds.V.Max);
        var displacement = last.OffsetFrom(first);
        if (!(displacement.Length > tolerance))
            return false;
        rate = displacement.Divide(bounds.Height);
        if (!rate.IsFinite)
            return false;
        var width = surface.ControlPointCountV;
        var controls = surface.ControlPoints;
        var weights = surface.Weights;
        // A linear translation in V has one weight per U control and offsets at the V Greville sites.
        var basis = new double[width];
        for (var j = 1; j < width; j++)
            basis[j] = surface.GetGrevilleCoordinates(0, j).Y - surface.GetGrevilleCoordinates(0, 0).Y;
        for (var i = 0; i < controls.Length; i += width)
        for (var j = 1; j < width; j++)
        {
            if (!weights.IsEmpty && weights[i] != weights[i + j] ||
                controls[i + j].OffsetFrom(controls[i]).Subtract(rate.Scale(basis[j])).Length > tolerance)
                return false;
        }
        return true;
    }

    private static BSplineCurve CreateExtrusionSectionTrim(BSplineCurve profile, Func<Point3d, double> station, bool swapped)
    {
        // For each Bézier span form the homogeneous graph (u W, v W, W).
        // Multiplying W by the linear parameter u raises the span degree once.
        var degree = profile.Degree + 1;
        var breaks = profile.Knots.ToArray().Where(knot => profile.DomainStart <= knot && knot <= profile.DomainEnd).Distinct().ToArray();
        var points = new List<Point3d>(checked(degree * (breaks.Length - 1) + 1));
        var weights = new List<double>(points.Capacity);
        var knots = new List<double>(checked(points.Capacity + degree + 1)) { breaks[0] };
        foreach (var knot in breaks)
            for (var i = 0; i < degree; i++)
                knots.Add(knot);
        knots.Add(breaks[^1]);
        for (var span = 1; span < breaks.Length; span++)
        {
            var a = breaks[span - 1];
            var b = breaks[span];
            var piece = profile.Extract(new(a, b));
            var source = piece.ControlPoints;
            var sourceWeights = piece.Weights;
            for (var j = span == 1 ? 0 : 1; j <= degree; j++)
            {
                var next = Math.Min(j, degree - 1);
                var previous = Math.Max(j - 1, 0);
                var fraction = j / (double)degree;
                var left = (1 - fraction) * (sourceWeights.IsEmpty ? 1 : sourceWeights[next]);
                var right = fraction * (sourceWeights.IsEmpty ? 1 : sourceWeights[previous]);
                var weight = left + right;
                var toNext = left / weight;
                var toPrevious = right / weight;
                var u = toNext * a + toPrevious * b;
                var v = toNext * station(source[next]) + toPrevious * station(source[previous]);
                points.Add(RingParameters(u, v, swapped));
                weights.Add(weight);
            }
        }
        return new(degree, points.ToArray(), knots.ToArray(), weights.ToArray());
    }

    private static double SamplePlaneArea(BrepEdge edge, Frame3d frame)
    {
        Span<Point3d> polygon = stackalloc Point3d[64];
        for (var i = 0; i < polygon.Length; i++)
            polygon[i] = frame.ToLocal(edge.Curve.Evaluate(edge.Interval.Evaluate(i / (double)polygon.Length)));
        return PlanarGeometry.SignedPolygonArea(polygon, new(0, 0, 1));
    }
}
