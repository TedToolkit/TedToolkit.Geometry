// Adapts the control circles and revolved support recovery in SolidCore's surface/implicit.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal ISurface3d? RecognizeAnalyticSupport(double torusClearance)
    {
        if (_weights.Length == 0)
            return null;
        var extent = 0d;
        var coordinateSize = 0d;
        var anchor = _controlPoints[0];
        foreach (var point in _controlPoints)
        {
            extent = Math.Max(extent, point.OffsetFrom(anchor).MaximumMagnitude);
            coordinateSize = Math.Max(coordinateSize, point.MaximumMagnitude);
        }
        if (!(extent > 0 && double.IsFinite(extent)))
            return null;
        // This tolerance only filters candidates. Containment uses the span coefficients.
        var localTolerance = 1e-10 * extent;
        var coordinateRoundoff = 8.881784197001252e-16 * coordinateSize;
        var positioningTolerance = Math.Max(localTolerance, coordinateRoundoff);
        try
        {
            foreach (var angularU in new[] { true, false })
                if (RecognizeRevolvedSupport(angularU, positioningTolerance, torusClearance) is { } support)
                    return support;

            if ((RecognizeParallelRuledCylinder(angularU: true) ?? RecognizeParallelRuledCylinder(angularU: false))
                is { } cylinder)
                return cylinder;

            if (DegreeU == 2 && DegreeV == 2 && coordinateRoundoff > localTolerance)
                return RecognizeSphereFromPoleRows(fixedU: false, coordinateRoundoff) ??
                    RecognizeSphereFromPoleRows(fixedU: true, coordinateRoundoff);
        }
        catch (ArithmeticException)
        {
            // Some ratio and chart scales cannot be represented during recognition.
        }
        return null;
    }

    private SphereSurface3d? RecognizeSphereFromPoleRows(bool fixedU, double coordinateRoundoff)
    {
        // A translated biquadratic sphere can lose agreement between independently
        // recovered isocircles (solidcore/src/surface/sphere.rs, #3131). Two exactly
        // collapsed clamped rows can instead propose the diameter of its support.
        var first = new BoundaryControlRow(this, fixedU ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MinimumV);
        var last = new BoundaryControlRow(this, fixedU ? SurfaceBoundarySides.MaximumU : SurfaceBoundarySides.MaximumV);
        if (!first.Clamped || !last.Clamped)
            return null;

        var startPole = first.Point(0);
        var endPole = last.Point(0);
        if (!endPole.OffsetFrom(startPole).TryGetLengthAndDirection(out var diameter, out var axis))
            return null;
        var radius = diameter * .5;
        // The diameter and reference direction must be resolved against world rounding.
        if (!(radius > SurfaceEffectiveZero && double.IsFinite(radius) && coordinateRoundoff <= 1e-6 * radius))
            return null;
        for (var i = 1; i < first.Count; i++)
            if (first.Point(i) != startPole || last.Point(i) != endPole)
                return null;

        var center = startPole.Midpoint(endPole);
        var referencePoint = fixedU
            ? Evaluate(double.Lerp(DomainU.Start, DomainU.End, .5), DomainV.Start)
            : Evaluate(DomainU.Start, double.Lerp(DomainV.Start, DomainV.End, .5));
        if (!referencePoint.OffsetFrom(center).TryGetLengthAndDirection(out var referenceLength, out var reference) ||
            !(referenceLength * axis.Cross(reference).Length > radius * .5) ||
            !Frame3d.TryCreateFromStep(center, axis, reference, out var frame))
            return null;

        var candidate = new SphereSurface3d(frame, radius);
        return LiesOnAnalyticSupport(candidate) ? candidate : null;
    }

    private ISurface3d? RecognizeRevolvedSupport(bool angularU, double tolerance, double torusClearance)
    {
        var (start, end) = angularU ? DomainV : DomainU;
        var sections = new List<Circle3d>(5);
        Circle3d? firstEnd = null;
        Circle3d? lastEnd = null;
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var parameter = double.Lerp(start, end, fraction);
            var section = angularU ? CreateIsoCurveAtV(parameter) : CreateIsoCurveAtU(parameter);
            if (TryReadSupportCircle(section, tolerance, out var circle))
            {
                sections.Add(circle);
                if (fraction == 0)
                    firstEnd = circle;
                else if (fraction == 1)
                    lastEnd = circle;
            }
        }
        if (sections.Count < 2)
            return null;

        if (firstEnd is { } bottom && lastEnd is { } top &&
            (angularU ? DegreeU == 2 && DegreeV == 1 && ControlPointCountV == 2 :
                DegreeV == 2 && DegreeU == 1 && ControlPointCountU == 2))
        {
            var useTop = top.Radius > bottom.Radius;
            var near = Math.Min(bottom.Radius, top.Radius);
            var far = Math.Max(bottom.Radius, top.Radius);
            var coordinate = Math.Max(bottom.Center.MaximumMagnitude, top.Center.MaximumMagnitude);
            // Surface of revolution p1.rs::circle_direction_is_lost. The start circle's
            // rounding is magnified at the opposite end of the cone.
            const double machineEpsilon = 2.220446049250313e-16;
            if (far > near && machineEpsilon * coordinate * (far / near) > 10 * 1e-12 * (1 + coordinate + far))
                return RecognizeConditionedCone(angularU, bottom, top, useTop);
        }

        var first = sections[0];
        var axis = first.Frame.ZAxis;
        var last = first;
        var height = 0d;
        foreach (var section in sections.Skip(1))
        {
            var offset = section.Center.OffsetFrom(first.Center);
            var axial = offset.Dot(axis);
            if (offset.Subtract(axis.Scale(axial)).Length > tolerance ||
                section.Frame.ZAxis.Cross(axis).Length > 1e-8)
                return null;
            if (Math.Abs(axial) > Math.Abs(height))
                (last, height) = (section, axial);
        }

        var (angularStart, angularEnd) = angularU ? DomainU : DomainV;
        var angularMiddle = double.Lerp(angularStart, angularEnd, .5);
        var profile = angularU ? CreateIsoCurveAtU(angularMiddle) : CreateIsoCurveAtV(angularMiddle);
        if (TryReadSupportCircle(profile, tolerance, out var meridian))
        {
            var offset = meridian.Center.OffsetFrom(first.Center);
            var origin = first.Center.Along(axis, offset.Dot(axis));
            var radial = meridian.Center.OffsetFrom(origin);
            var major = radial.Length;
            if (major <= tolerance && Frame3d.TryCreateFromStep(meridian.Center, axis, first.Frame.XAxis, out var sphereFrame))
                return Certified(new SphereSurface3d(sphereFrame, meridian.Radius));
            if (double.IsFinite(major) && major - meridian.Radius > torusClearance &&
                Frame3d.TryCreateFromStep(origin, axis, radial, out var torusFrame))
                return Certified(new TorusSurface3d(torusFrame, major, meridian.Radius));
            return null;
        }

        if (!(Math.Abs(height) > 0) || !Frame3d.TryCreateFromStep(first.Center, axis, first.Frame.XAxis, out var frame))
            return null;
        var radiusChange = last.Radius - first.Radius;
        if (Math.Abs(radiusChange) <= tolerance && Certified(new CylinderSurface3d(frame, first.Radius)) is { } cylinder)
            return cylinder;
        var angle = Math.Atan(radiusChange / height);
        if (!(Math.Abs(angle) is > 1e-12 and < Math.PI / 2 - 1e-12))
            return null;
        return Frame3d.TryCreateFromStep(first.Center, axis.Scale(Math.Sign(angle)), frame.XAxis, out var coneFrame)
            ? Certified(new ConeSurface3d(coneFrame, first.Radius, Math.Abs(angle))) : null;

        ISurface3d? Certified(ISurface3d support) => LiesOnAnalyticSupport(support) ? support : null;
    }

    // SolidCore surface/cone/p2.rs::is_nurb_surface_cone_on and surface/surf_of_revolution/p1.rs:
    // take the sweep reference at the better-conditioned end of a line-generated cone.
    private ConeSurface3d? RecognizeConditionedCone(bool angularU, Circle3d bottom, Circle3d top, bool useTop)
    {
        var centers = top.Center.OffsetFrom(bottom.Center);
        if (!centers.TryGetLengthAndDirection(out var height, out var axis) || !(height > 0 && double.IsFinite(height)))
            return null;

        var radialChange = top.Radius - bottom.Radius;
        var angle = Math.Atan(Math.Abs(radialChange) / height);
        if (!(angle is > 1e-12 and < Math.PI / 2 - 1e-12))
            return null;
        if (radialChange < 0)
            axis = axis.Scale(-1);

        var firstPoint = Evaluate(DomainU.Start, DomainV.Start);
        var lastPoint = angularU ? Evaluate(DomainU.Start, DomainV.End) : Evaluate(DomainU.End, DomainV.Start);
        var bottomReference = firstPoint.OffsetFrom(bottom.Center);
        var topReference = lastPoint.OffsetFrom(top.Center);
        // Both end circles must measure the same sweep rather than turning through the axis
        // or twisting from one end to the other.
        const double angleTolerance = 1e-6;
        if (!bottomReference.TryNormalizeDirection(out var bottomDirection) ||
            !topReference.TryNormalizeDirection(out var topDirection) || bottomDirection.AngleTo(topDirection) > angleTolerance)
            return null;
        var bottomSweepEnd = angularU ? Evaluate(DomainU.End, DomainV.Start) : Evaluate(DomainU.Start, DomainV.End);
        var topSweepEnd = Evaluate(DomainU.End, DomainV.End);
        if (!bottomSweepEnd.OffsetFrom(bottom.Center).TryNormalizeDirection(out var bottomEndDirection) ||
            !topSweepEnd.OffsetFrom(top.Center).TryNormalizeDirection(out var topEndDirection) ||
            bottomEndDirection.AngleTo(topEndDirection) > angleTolerance)
            return null;

        // A reliable X direction is the radial vector at the actual first sweep parameter,
        // regardless of which Bézier triangle was used to recover the supporting circle.
        var reference = useTop ? topReference : bottomReference;
        if (!Frame3d.TryCreateFromStep(bottom.Center, axis, reference, out var frame))
            return null;
        var candidate = new ConeSurface3d(frame, bottom.Radius, angle);
        // The conditioned frame proposes the cone; the whole-form positive-nappe certificate still decides.
        return LiesOnAnalyticSupport(candidate) ? candidate : null;
    }

    private CylinderSurface3d? RecognizeParallelRuledCylinder(bool angularU)
    {
        var angularDegree = angularU ? DegreeU : DegreeV;
        var rulingDegree = angularU ? DegreeV : DegreeU;
        var rulingControls = angularU ? ControlPointCountV : ControlPointCountU;
        if (angularDegree != 2 || rulingDegree != 1 || rulingControls != 2)
            return null;

        var rowCount = angularU ? ControlPointCountU : ControlPointCountV;
        var across = angularU ? ControlPointCountV : 1;
        var along = angularU ? 1 : ControlPointCountV;
        var axisCandidate = default(Vector3d);
        var coordinateMagnitudes = default(Vector3d);
        for (var i = 0; i < rowCount; i++)
        {
            var first = i * across;
            var last = first + along;
            if (_weights[first] != _weights[last])
                return null;
            var ruling = _controlPoints[last].OffsetFrom(_controlPoints[first]);
            if (!ruling.IsFinite)
                return null;
            if (ruling.MaximumMagnitude > axisCandidate.MaximumMagnitude)
                axisCandidate = ruling;
            coordinateMagnitudes = IncludeCoordinateMagnitudes(coordinateMagnitudes, _controlPoints[first]);
            coordinateMagnitudes = IncludeCoordinateMagnitudes(coordinateMagnitudes, _controlPoints[last]);
        }
        if (!axisCandidate.TryNormalizeDirection(out var axis))
            return null;

        var perpendicularScale = PerpendicularCoordinateScale(axis, coordinateMagnitudes);
        var rulingTolerance = ((RoundedInterval)perpendicularScale)
            .TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(32))).High;
        if (!double.IsFinite(rulingTolerance))
            return null;
        var roundedAxis = new RoundedVector3d(axis);
        var origin = _controlPoints[0];
        var controls = new Point3d[rowCount];
        var weights = new double[rowCount];
        for (var i = 0; i < rowCount; i++)
        {
            var first = i * across;
            var point = _controlPoints[first];
            var ruling = new RoundedVector3d(_controlPoints[first + along]) - new RoundedVector3d(point);
            if (!(ruling.Dot(roundedAxis).Low > 0 && ruling.Cross(roundedAxis).ScaledLength().High <= rulingTolerance))
                return null;

            var projected = point.Along(axis, -point.OffsetFrom(origin).Dot(axis));
            if (!projected.IsFinite)
                return null;
            controls[i] = projected;
            weights[i] = _weights[first];
        }

        var profile = BSplineCurve.FromControlNet(angularDegree, controls, angularU ? _knotsU : _knotsV, weights);
        if (!TryReadSupportCircle(profile, rulingTolerance, out var circle))
            return null;
        if (circle.Frame.ZAxis.Dot(axis) < 0)
            axis = axis.Scale(-1);
        if (!Frame3d.TryCreateFromStep(circle.Center, axis, circle.Frame.XAxis, out var frame))
            return null;

        var cylinder = new CylinderSurface3d(frame, circle.Radius);
        // The projected row only proposes a cylinder. Use a radial-distance enclosure on the
        // original net with an allowance for coordinate, projection and frame roundoff.
        var radialScale = PerpendicularCoordinateScale(frame.ZAxis,
            IncludeCoordinateMagnitudes(coordinateMagnitudes, frame.Origin));
        var radialTolerance = ((RoundedInterval)radialScale).TightAdd(circle.Radius)
            .TightMultiply(Math.BitIncrement(CertifiedGeometry.Gamma(64))).TightAdd(rulingTolerance).High;
        return double.IsFinite(radialTolerance) && AnalyticImplicitSupport.TryRead(cylinder, out var equation) &&
            ProveRadialStrip(ActiveSurfaceBounds, equation, radialTolerance, default) ? cylinder : null;

        static Vector3d IncludeCoordinateMagnitudes(Vector3d magnitudes, Point3d point) => new(
            Math.Max(magnitudes.X, Math.Abs(point.X)),
            Math.Max(magnitudes.Y, Math.Abs(point.Y)),
            Math.Max(magnitudes.Z, Math.Abs(point.Z)));

        static double PerpendicularCoordinateScale(Vector3d direction, Vector3d magnitudes)
        {
            // Bound the unsigned terms in each cross component before taking its norm.
            var x = (RoundedInterval)Math.Abs(direction.X);
            var y = (RoundedInterval)Math.Abs(direction.Y);
            var z = (RoundedInterval)Math.Abs(direction.Z);
            var crossMagnitudes = new RoundedVector3d(
                y.TightMultiply(magnitudes.Z).TightAdd(z.TightMultiply(magnitudes.Y)),
                z.TightMultiply(magnitudes.X).TightAdd(x.TightMultiply(magnitudes.Z)),
                x.TightMultiply(magnitudes.Y).TightAdd(y.TightMultiply(magnitudes.X)));
            return crossMagnitudes.ScaledLength().High;
        }
    }

    private static bool TryReadSupportCircle(BSplineCurve curve, double tolerance, out Circle3d circle)
    {
        circle = default;
        if (curve.Weights.IsEmpty || curve.Degree < 2)
            return false;
        if (curve.Degree != 2)
            return curve.TryReadOffsetCircle(tolerance, out circle, out _);

        var largestTriangle = 0d;
        foreach (var (interval, _) in ReadSpans(curve.Knots.ToArray(), curve.Degree, new(curve.DomainStart, curve.DomainEnd)))
        {
            var span = curve.Extract(interval).ControlPoints;
            var leg = span[1].OffsetFrom(span[0]);
            var chord = span[2].OffsetFrom(span[0]);
            if (!leg.TryNormalizeDirection(out var tangent) || !chord.TryNormalizeDirection(out var across))
                continue;
            var cross = tangent.Cross(across);
            var sine = cross.Length;
            var strength = sine * Math.Min(leg.Length, chord.Length);
            if (!(sine > 1e-12 && strength > largestTriangle) || !cross.TryNormalizeDirection(out var normal))
                continue;
            var radius = leg.Length * tangent.Dot(across) / sine;
            var inward = normal.Cross(tangent);
            var center = span[0].Along(inward, radius);
            if (!(radius > 0 && double.IsFinite(radius)) ||
                !Frame3d.TryCreateFromStep(center, normal, inward.Scale(-1), out var frame))
                continue;
            largestTriangle = strength;
            circle = new(frame, radius);
        }
        return largestTriangle > 0;
    }
}
