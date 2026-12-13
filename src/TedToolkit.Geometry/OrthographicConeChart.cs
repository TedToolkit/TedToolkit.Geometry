// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the on-chart residual and trim tests of SolidCore's hlr/silhouette.rs::inside_ranges.

namespace TedToolkit.Geometry;

internal sealed class OrthographicConeChart(BSplineSurface surface, Point3d apex, Vector3d axis, bool angularU,
    BSplineCurve angle, ParameterInterval angleDomain, ParameterInterval heightDomain, ParameterInterval naturalHeight,
    double firstHeight, double middleHeight, double lastHeight, double turn, RoundedInterval heightBounds)
{
    internal const int MaximumWitnessCount = 8;

    internal static bool TryPrepare(BSplineSurface surface, ConeSurface3d cone, Bounds2d domain, out OrthographicConeChart? chart)
    {
        try
        {
            chart = ReadFoldedChart(surface, cone, domain);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            chart = null;
        }
        // Keep the prior HLR admission for other charts. A cone that needed the new nappe proof also needs an inverse.
        return chart is not null || surface.LiesOnCone(cone.Frame, cone.RadiusAtOrigin, cone.Slope, refineNappe: false);
    }

    private static OrthographicConeChart? ReadFoldedChart(BSplineSurface surface, ConeSurface3d cone, Bounds2d domain)
    {
        if (surface is not { DegreeU: 2, DegreeV: 2, ControlPointCountU: 3, ControlPointCountV: 3, Weights.Length: 9 })
            return null;
        var tip = cone.Frame.Origin.Along(cone.Frame.ZAxis, -cone.RadiusAtOrigin / cone.Slope);
        var axis = cone.Frame.ZAxis.Scale(Math.Sign(cone.Slope));
        var roundedAxis = new RoundedVector3d(axis);
        var roundedTip = new RoundedVector3d(cone.Frame.Origin) - new RoundedVector3d(cone.Frame.ZAxis) *
            ((RoundedInterval)cone.RadiusAtOrigin).TightDivide(cone.Slope);
        var size = surface.GetControlNetBounds().Size.Length;
        var allowance = CertifiedGeometry.Gamma(256) * (1 + size + tip.MaximumMagnitude);
        if (!tip.IsFinite || !roundedTip.IsFinite || !(allowance <= 1e-10 * size))
            return null;

        return Read(angularU: true) ?? Read(angularU: false);

        OrthographicConeChart? Read(bool angularU)
        {
            var active = surface.ActiveSurfaceBounds;
            var naturalHeight = angularU ? active.V : active.U;
            var naturalAngle = angularU ? active.U : active.V;
            var heightDomain = angularU ? domain.V : domain.U;
            var angleDomain = angularU ? domain.U : domain.V;
            if (!(heightDomain.Length > 0 && angleDomain.Length > 0 && naturalHeight.Contains(heightDomain.Min) &&
                naturalHeight.Contains(heightDomain.Max) && naturalAngle.Contains(angleDomain.Min) && naturalAngle.Contains(angleDomain.Max)))
                return null;

            // Each angular control keeps one weight down its longitudinal row. A common signed height polynomial
            // scales every angular control about the apex, including controls below the apex of the proved nappe.
            var height = new RoundedInterval[3];
            for (var j = 0; j < height.Length; j++)
                height[j] = Relative(0, j).Dot(roundedAxis);
            var reference = height[0].Low >= height[2].Low ? 0 : 2;
            if (!(height[reference].Low > 32 * allowance))
                return null;
            for (var i = 0; i < 3; i++)
            {
                var weight = surface.Weights[Index(i, reference)];
                var direction = Relative(i, reference);
                for (var j = 0; j < 3; j++)
                {
                    if (surface.Weights[Index(i, j)] != weight ||
                        (Relative(i, j) - direction * height[j].TightDivide(height[reference])).ScaledLength().High > allowance)
                        return null;
                }
            }

            var heightCurve = (angularU ? surface.CreateIsoCurveAtU(naturalAngle.Min) : surface.CreateIsoCurveAtV(naturalAngle.Min))
                .Extract(naturalHeight);
            if (heightCurve.ControlPoints.Length != 3 || !heightCurve.Weights.IsEmpty &&
                (heightCurve.Weights[0] != heightCurve.Weights[1] || heightCurve.Weights[0] != heightCurve.Weights[2]))
                return null;
            var h0 = heightCurve.ControlPoints[0].OffsetFrom(tip).Dot(axis);
            var h1 = heightCurve.ControlPoints[1].OffsetFrom(tip).Dot(axis);
            var h2 = heightCurve.ControlPoints[2].OffsetFrom(tip).Dot(axis);
            var down = h0 - h1;
            var up = h2 - h1;
            if (!(down > allowance && up > allowance))
                return null;
            var fold = naturalHeight.Evaluate(down / (down + up));
            if (!(naturalHeight.Min < fold && fold < naturalHeight.Max))
                return null;

            var station = h0 >= h2 ? naturalHeight.Min : naturalHeight.Max;
            var angleCurve = angularU ? surface.CreateIsoCurveAtV(station) : surface.CreateIsoCurveAtU(station);
            var first = angleCurve.Evaluate(naturalAngle.Min).OffsetFrom(tip);
            var last = angleCurve.Evaluate(naturalAngle.Max, SplineKnotSide.Left).OffsetFrom(tip);
            if (!(Math.Abs(first.Cross(last).Dot(axis)) > allowance * size))
                return null;
            var heightBounds = surface.EncloseOrthographicConeHeight(domain, tip, roundedAxis, angularU, fold);
            return heightBounds.IsFinite
                ? new(surface, tip, axis, angularU, angleCurve, angleDomain, heightDomain, naturalHeight, h0, h1, h2, fold, heightBounds)
                : null;

            int Index(int angle, int height) => angularU ? angle * 3 + height : height * 3 + angle;
            RoundedVector3d Relative(int angle, int height) => new RoundedVector3d(surface.ControlPoints[Index(angle, height)]) - roundedTip;
        }
    }

    // False leaves chart membership unresolved. True with no witnesses proves there is no admissible station.
    internal bool TryFindWitnesses(Point3d point, double tolerance, Span<SurfacePointDrop> witnesses, out int count)
    {
        count = 0;
        var offset = point.OffsetFrom(apex);
        var roundedAxis = new RoundedVector3d(axis);
        var queryHeight = (new RoundedVector3d(point) - new RoundedVector3d(apex)).Dot(roundedAxis);
        var heightTolerance = ((RoundedInterval)tolerance).TightMultiply(roundedAxis.ScaledLength()).High;
        var feasibleHeight = heightBounds.TightAdd(new(-heightTolerance, heightTolerance));
        if (queryHeight.High < feasibleHeight.Low || queryHeight.Low > feasibleHeight.High)
            return true;

        var height = offset.Dot(axis);
        var radial = offset.Subtract(axis.Scale(height));
        if (!radial.TryGetLengthAndDirection(out var radialLength, out var direction))
            return false;
        var directionTolerance = CertifiedGeometry.Gamma(1024) + CertifiedGeometry.Gamma(32) *
            (1 + point.MaximumMagnitude + apex.MaximumMagnitude) / radialLength;
        if (!(directionTolerance <= 1e-4))
            return false;
        var normal = axis.Cross(direction);
        var stations = new HashSet<double>();
        foreach (var root in angle.IntersectPlane(new(apex, normal), angleDomain))
        {
            if (root.IsRange)
                return false;
            stations.Add(root.Parameters.Min);
        }
        // Endpoints cover roundoff in the angular equation. Test at the reference radius so an
        // opposite generator cannot be accepted because its near-apex spatial distance is small.
        stations.Add(angleDomain.Min);
        stations.Add(angleDomain.Max);
        if (stations.Count > MaximumWitnessCount / 2)
            return false;

        var between = heightDomain.Clamp(turn);
        var lower = ReadHeightStation(height, heightDomain.Min, between);
        var upper = ReadHeightStation(height, between, heightDomain.Max);
        foreach (var angular in stations.Order())
        {
            var sample = angle.Evaluate(angular, angular == angle.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
            var local = sample.OffsetFrom(apex);
            if (!local.Subtract(axis.Scale(local.Dot(axis))).TryNormalizeDirection(out var sampleDirection) ||
                sampleDirection.Subtract(direction).Length > directionTolerance)
                continue;
            if (ReadWitness(angular, lower) is { } first)
                witnesses[count++] = first;
            if (upper != lower && ReadWitness(angular, upper) is { } last)
                witnesses[count++] = last;
        }
        return true;

        SurfacePointDrop? ReadWitness(double angular, double axial)
        {
            var uv = angularU ? new Point2d(angular, axial) : new Point2d(axial, angular);
            var lift = surface.Evaluate(uv.X, uv.Y);
            var distance = lift.OffsetFrom(point).Length;
            return distance <= tolerance ? new(uv, lift, distance, HasMultipleSolutions: lower != upper) : null;
        }
    }

    private double ReadHeightStation(double target, double first, double last)
    {
        if (first == last)
            return first;
        var low = HeightAt(first);
        var high = HeightAt(last);
        var increasing = low < high;
        if (target <= Math.Min(low, high))
            return increasing ? first : last;
        if (target >= Math.Max(low, high))
            return increasing ? last : first;
        for (var i = 0; i < 56; i++)
        {
            var middle = double.Lerp(first, last, .5);
            if (!(middle > first && middle < last))
                break;
            var height = HeightAt(middle);
            if (height == target)
                return middle;
            if ((height < target) == increasing)
                first = middle;
            else
                last = middle;
        }
        return Math.Abs(HeightAt(first) - target) <= Math.Abs(HeightAt(last) - target) ? first : last;
    }

    private double HeightAt(double station)
    {
        var t = (station - naturalHeight.Min) / naturalHeight.Length;
        return double.Lerp(double.Lerp(firstHeight, middleHeight, t), double.Lerp(middleHeight, lastHeight, t), t);
    }
}

public sealed partial class BSplineSurface
{
    // The certified folded chart has one degree-two span in each axis, including when unclamped.
    // Splitting at its fold sharpens the height hull without sampling or assuming an extremum station is exact.
    internal RoundedInterval EncloseOrthographicConeHeight(Bounds2d domain, Point3d apex, RoundedVector3d axis,
        bool angularU, double fold)
    {
        var range = angularU ? domain.V : domain.U;
        return range.Min < fold && fold < range.Max
            ? Enclose(new(range.Min, fold)).Hull(Enclose(new(fold, range.Max)))
            : Enclose(range);

        RoundedInterval Enclose(ParameterInterval interval)
        {
            var cell = angularU ? new Bounds2d(domain.U, interval) : new Bounds2d(interval, domain.V);
            var controls = ExtractSectionControls(this, cell, DegreeU, DegreeV, apex, 1);
            RoundedInterval? bound = null;
            foreach (var control in controls)
            {
                var height = new RoundedVector3d(control.X, control.Y, control.Z).Dot(axis).TightDivide(control.Weight);
                if (!(control.Weight.Low > 0) || !height.IsFinite)
                    return RoundedInterval.Whole;
                bound = bound is { } current ? current.Hull(height) : height;
            }
            return bound ?? RoundedInterval.Whole;
        }
    }
}
