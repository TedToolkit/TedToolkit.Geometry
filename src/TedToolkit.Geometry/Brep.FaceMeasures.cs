// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Also adapts polynomial_iso_lines and the nested quadrature in mass/integrator/properties.rs.
// Adapts SmApiFaceComputeArea, SmApiFaceComputeCentroid, and SmFace::ComputePreciseProperties in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>The unsigned surface area and spatial area centroid of a trimmed face.</summary>
/// <param name="Area">The geometric area in square model units.</param>
/// <param name="Centroid">The model-space centroid of the area distribution.</param>
public readonly record struct BrepFaceAreaCentroid(double Area, Point3d Centroid);

public sealed partial class Brep
{
    /// <summary>Measures the geometric area inside the face's trims.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="relativeTolerance">The finite positive relative integration tolerance, at most one.</param>
    /// <returns>The unsigned area, with holes subtracted.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or relative tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required integral or the area cannot be resolved in double precision.</exception>
    public double GetFaceArea(BrepFaceId face, double relativeTolerance = 1e-6)
    {
        var entity = RequireFaceForQuery(face);
        SplineArcLength.ValidateRelativeTolerance(relativeTolerance);
        return new FaceIntegration(this, entity, relativeTolerance, FaceIntegral.Area).MeasureArea().Area;
    }

    /// <summary>Measures the area and centroid of the surface inside the face's trims.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="result">The geometric area and centroid on success, or default.</param>
    /// <param name="relativeTolerance">The finite positive relative integration tolerance, at most one.</param>
    /// <returns>Whether the measured area is at least 1e-12 square model units.</returns>
    /// <remarks>The area centroid can lie off the support surface or inside a hole.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID or relative tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A required integral or the result cannot be resolved in double precision.</exception>
    public bool TryGetFaceAreaCentroid(BrepFaceId face, out BrepFaceAreaCentroid result, double relativeTolerance = 1e-6)
    {
        var entity = RequireFaceForQuery(face);
        SplineArcLength.ValidateRelativeTolerance(relativeTolerance);
        var measured = new FaceIntegration(this, entity, relativeTolerance, FaceIntegral.AreaCentroid).MeasureArea();
        result = default;
        if (measured.Area < 1e-12)
            return false;
        result = measured;
        return true;
    }

    private enum FaceIntegral
    {
        Area,
        AreaCentroid,
        AreaMoments,
        OffsetArea,
        Volume,
        MassProperties,
    }

    private sealed partial class FaceIntegration
    {
        private const int AreaIndex = 0;
        private readonly BSplineSurface _surface;
        private readonly Bounds2d _chart;
        private readonly bool _continueEndSpans;
        private readonly (BSplineCurve Curve, bool Reversed)[] _trims;
        private readonly double _baseV;
        private readonly double[] _knotsV;
        private readonly Point3d _origin;
        private readonly double _scale;
        private readonly double _normalizedHalfThickness;
        private readonly double _accuracy;
        private readonly FaceIntegral _integral;
        private readonly double[] _componentScale;
        private readonly CompensatedSum[] _total;
        private readonly BoundaryDensity _inner;
        private readonly MassWorkScope _work;
        private readonly PlanarSurface3d? _affinePlane;
        private SplineKnotSide _stripSideU;
        private double _stripU;
        private double _stripStart;
        private double _stripEnd;

        internal FaceIntegration(Brep body, BrepFace face, double tolerance, FaceIntegral integral,
            Bounds3d? frame = null, double halfThickness = 0, Func<int, int, BrepTrim, BrepTrim>? recoverTrim = null,
            MassWorkScope work = default)
        {
            _work = work;
            _surface = face.Surface;
            _chart = _surface.ActiveSurfaceBounds;
            var controlBounds = frame ?? _surface.GetControlNetBounds();
            _origin = controlBounds.Min.Midpoint(controlBounds.Max);
            _scale = Math.Max(controlBounds.MaximumLength, halfThickness);
            if (!double.IsFinite(_scale) || !_origin.IsFinite)
                throw new ArithmeticException("The face exceeds the range of the integration coordinates.");
            if (_scale == 0)
                _scale = 1;
            _normalizedHalfThickness = halfThickness / _scale;

            _accuracy = Math.Max(double.Epsilon, tolerance / 10);
            _integral = integral;
            _componentScale = integral switch
            {
                FaceIntegral.AreaCentroid => [.001, .0001, .0001, .0001],
                FaceIntegral.AreaMoments => [.001, .0001, .0001, .0001, .00001, .00001, .00001, .00001, .00001, .00001],
                FaceIntegral.Volume => [.0001],
                FaceIntegral.MassProperties => [.001, .0001, .0001, .0001, .0001, .00001, .00001, .00001, .00001, .00001, .00001],
                _ => [.001],
            };
            _total = new CompensatedSum[_componentScale.Length];
            _inner = EvaluateDensity;
            _affinePlane = halfThickness == 0 ? face.Plane : null;

            var trims = new List<(BSplineCurve Curve, bool Reversed)>();
            var resolution = Math.Max(double.Epsilon, 1e-12 * Math.Max(_chart.Width, _chart.Height));
            var baseV = _chart.Min.Y;
            var integrationChart = _chart;
            var plane = face.Plane;
            var closeBoundary = _integral is FaceIntegral.Volume or FaceIntegral.MassProperties;
            for (var loopIndex = 0; loopIndex < face.Loops.Length; loopIndex++)
            {
                var loop = body.GetLoop(face.Loops[loopIndex]);
                if (loopIndex == 0 && loop.TrimCount != 0)
                    baseV = _chart.Max.Y;
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.ParameterCurve is null && recoverTrim is not null)
                        trim = recoverTrim(loopIndex, i, trim);
                    var curve = trim.ParameterCurve ?? throw new ArithmeticException("A required face trim could not be evaluated.");
                    var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                    var spline = BrepCurveGeometry.ToBoundedSpline(curve, range, resolution).Reparameterize(new(0, 1));
                    trims.Add((spline, trim.IsReversed));
                    foreach (var point in spline.ControlPoints)
                    {
                        if (loopIndex == 0)
                            baseV = Math.Min(baseV, point.Y);
                    if (plane is not null || closeBoundary || _integral == FaceIntegral.AreaMoments)
                            integrationChart = integrationChart.Include(new(point.X, point.Y));
                    }
                }
            }
            // An affine plane extends beyond its stored patch. A tolerance repair can move
            // valid trims outside that rectangle, and their contribution still belongs to the integral.
            if (plane is not null && integrationChart != _chart)
            {
                _chart = integrationChart;
                _surface = plane.CreatePatch(_chart);
            }
            else if (integrationChart != _chart && TryContinueMeasureSurface(face.NurbsForm, integrationChart) is { } continued)
            {
                _chart = integrationChart;
                _surface = continued;
            }
            else if (integrationChart != _chart && CertifiedSplinePartials.TryCertifyContinuedWeights(face.NurbsForm, integrationChart))
            {
                _chart = integrationChart;
                _surface = face.NurbsForm;
                _continueEndSpans = true;
            }
            _trims = trims.ToArray();
            _baseV = _chart.V.Clamp(baseV);
            _knotsV = ReadKnots(_surface.KnotsV, _chart.V);
            if (_trims.Length != 0 && closeBoundary)
                _closureBoundary = (body, face);
        }

        internal BrepFaceAreaCentroid MeasureArea()
        {
            var area = MeasureScaledArea().ToDouble();
            var signedArea = _total[AreaIndex].Value;
            if (!double.IsFinite(area))
                throw new ArithmeticException("The area exceeds the finite double-precision range.");
            if (_total.Length == 1 || area < 1e-12)
                return new(area, default);

            var x = _total[1].Value / signedArea;
            var y = _total[2].Value / signedArea;
            var z = _total[3].Value / signedArea;
            var centroid = _origin.Along(new Vector3d(x, y, z), _scale);
            if (!centroid.IsFinite)
                throw new ArithmeticException("The centroid exceeds the finite double-precision range.");
            return new(area, centroid);
        }

        internal ScaledNumber MeasureScaledArea()
        {
            Integrate();
            var scale = ScaledNumber.From(_scale);
            return ScaledNumber.From(Math.Abs(_total[AreaIndex].Value)).Multiply(scale).Multiply(scale);
        }

        internal double MeasureNormalized(Span<double> destination)
        {
            var spread = Integrate();
            for (var component = 0; component < destination.Length; component++)
                destination[component] = _total[component].Value;
            return spread;
        }

        private double Integrate()
        {
            if (_trims.Length == 0)
                IntegrateUntrimmed();
            else
                foreach (var (curve, reversed) in _trims)
                    IntegrateTrim(curve, reversed ? 1 : -1);
            // Count the surface and its closure as separate volume summands, without changing their accumulated sum.
            var volumeComponent = _integral == FaceIntegral.MassProperties ? 1 : 0;
            var surfaceVolume = _total[volumeComponent].Value;
            if (_closureBoundary is { } boundary)
                IntegrateBoundaryClosure(boundary.Body, boundary.Face);
            return Math.Abs(surfaceVolume) + Math.Abs(_total[volumeComponent].Value - surfaceVolume);
        }

        private void IntegrateTrim(BSplineCurve curve, int sign)
        {
            var trace = new CurveOnSurface(_surface, curve, _chart, _continueEndSpans);
            var breaks = trace.GetBreaks();
            var interval = default(ParameterInterval);
            var polynomial = _affinePlane is not null && curve.Degree == 1 && curve.Weights.IsEmpty;
            BoundaryDensity density = IntegrateBoundarySample;
            Span<double> span = stackalloc double[_total.Length];
            for (var i = 1; i < breaks.Length; i++)
            {
                interval = new(breaks[i - 1].Parameter, breaks[i].Parameter);
                IntegrateFaceSpan(density, span, polynomial);
                Accumulate(span);
            }

            void IntegrateBoundarySample(double fraction, Span<double> derivative)
            {
                var parameter = interval.Evaluate(fraction);
                var side = parameter == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
                var (uv, rateU, sideU) = trace.EvaluateIntegrationUv(parameter, side);
                var rate = sign * rateU * interval.Length;
                if (rate == 0)
                {
                    derivative.Clear();
                    return;
                }
                IntegrateStrip(uv.X, sideU, uv.Y, Math.Abs(rate), derivative);
                for (var component = 0; component < derivative.Length; component++)
                    derivative[component] *= rate;
            }
        }

        private void IntegrateUntrimmed()
        {
            var knots = ReadKnots(_surface.KnotsU, _chart.U);
            var interval = default(ParameterInterval);
            BoundaryDensity density = IntegrateSample;
            Span<double> span = stackalloc double[_total.Length];
            for (var i = 1; i < knots.Length; i++)
            {
                interval = new(knots[i - 1], knots[i]);
                IntegrateFaceSpan(density, span, _affinePlane is not null);
                Accumulate(span);
            }

            void IntegrateSample(double fraction, Span<double> derivative)
            {
                var u = interval.Evaluate(fraction);
                var side = u == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
                IntegrateStrip(u, side, _chart.Max.Y, interval.Length, derivative);
                for (var component = 0; component < derivative.Length; component++)
                    derivative[component] *= interval.Length;
            }
        }

        private void IntegrateStrip(double u, SplineKnotSide sideU, double v, double outerRate, Span<double> result)
        {
            result.Clear();
            if (v <= _baseV)
                return;
            _stripU = u;
            _stripSideU = sideU;
            _stripStart = _baseV;
            Span<double> span = stackalloc double[_total.Length];
            foreach (var knot in _knotsV)
            {
                if (knot <= _stripStart)
                    continue;
                _stripEnd = Math.Min(v, knot);
                IntegrateFaceSpan(_inner, span, _affinePlane is not null, outerRate);
                for (var component = 0; component < result.Length; component++)
                    result[component] += span[component];
                if (_stripEnd == v)
                    return;
                _stripStart = _stripEnd;
            }
        }

        private void EvaluateDensity(double fraction, Span<double> derivative)
        {
            var v = double.Lerp(_stripStart, _stripEnd, fraction);
            var side = v == _stripEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            // Keep the plane's constant partials and its constant coordinates exact at every quadrature node.
            var (position, du, dv) = _affinePlane?.EvaluateWithDerivatives(_stripU, v) ?? (_continueEndSpans
                ? CertifiedSplinePartials.ContinueBoundary(new(_surface), new(_stripU, v), true, _stripSideU, side)
                : _surface.EvaluateWithDerivatives(_stripU, v, _stripSideU, side));
            var normalizedU = du.Divide(_scale);
            var normalizedV = dv.Divide(_scale);
            var width = _stripEnd - _stripStart;
            var normal = normalizedU.Cross(normalizedV.Scale(width));
            switch (_integral)
            {
                case FaceIntegral.OffsetArea:
                    if (!_surface.TryEvaluateNormalDerivatives(_stripU, v, out var jet, _stripSideU, side))
                        throw new ArithmeticException("The offset normal derivatives could not be evaluated.");
                    // The offset tangents are S_u +/- h N_u and S_v +/- h N_v.
                    var offsetU = jet.DerivativeU.Scale(_normalizedHalfThickness);
                    var offsetV = jet.DerivativeV.Scale(_normalizedHalfThickness);
                    var positive = normalizedU.Add(offsetU).Cross(normalizedV.Add(offsetV).Scale(width)).Length;
                    var negative = normalizedU.Subtract(offsetU).Cross(normalizedV.Subtract(offsetV).Scale(width)).Length;
                    derivative[AreaIndex] = positive / 2 + negative / 2;
                    break;
                case FaceIntegral.Volume:
                    derivative[0] = ((position.Z - _origin.Z) / _scale) * normal.Z;
                    break;
                case FaceIntegral.MassProperties:
                    EvaluateMassDensity(position.OffsetFrom(_origin).Divide(_scale), normal, derivative);
                    break;
                default:
                    var density = normal.Length;
                    derivative[AreaIndex] = density;
                    if (_integral is FaceIntegral.AreaCentroid or FaceIntegral.AreaMoments)
                    {
                        var offset = position.OffsetFrom(_origin).Divide(_scale);
                        derivative[1] = density * offset.X;
                        derivative[2] = density * offset.Y;
                        derivative[3] = density * offset.Z;
                        if (_integral == FaceIntegral.AreaMoments)
                        {
                            derivative[4] = derivative[1] * offset.X;
                            derivative[5] = derivative[2] * offset.Y;
                            derivative[6] = derivative[3] * offset.Z;
                            derivative[7] = derivative[2] * offset.Z;
                            derivative[8] = derivative[3] * offset.X;
                            derivative[9] = derivative[1] * offset.Y;
                        }
                    }
                    break;
            }
        }

        private static void EvaluateMassDensity(Vector3d offset, Vector3d normal, Span<double> derivative)
        {
            var (x, y, z) = offset;
            var flux = z * normal.Z;
            // A monomial containing z^k has the z antiderivative z^(k+1)/(k+1).
            derivative[0] = normal.Length;
            derivative[1] = flux;
            derivative[2] = x * flux;
            derivative[3] = y * flux;
            derivative[4] = z * flux / 2;
            derivative[5] = x * x * flux;
            derivative[6] = y * y * flux;
            derivative[7] = z * z * flux / 3;
            derivative[8] = y * z * flux / 2;
            derivative[9] = z * x * flux / 2;
            derivative[10] = x * y * flux;
        }

        private void IntegrateFaceSpan(BoundaryDensity density, Span<double> result, bool polynomial, double outerRate = 1)
        {
            if (!polynomial)
            {
                IntegrateBoundarySpan(density, result, outerRate);
                return;
            }

            // On an affine plane the iso integral has degree at most three. Its boundary
            // integrand on a straight nonrational trim has degree at most four.
            _work.Poll();
            ReadBoundaryDensity(density, .5, result);
            Span<double> differences = stackalloc double[result.Length];
            Span<double> sample = stackalloc double[result.Length];
            differences.Clear();
            var sideNode = GaussLegendreRule.GetNodes(3)[2];
            for (var side = -1; side <= 1; side += 2)
            {
                ReadBoundaryDensity(density, .5 + side * .5 * sideNode.Location, sample);
                for (var i = 0; i < result.Length; i++)
                    differences[i] += sideNode.Weight * (sample[i] - result[i]);
            }
            for (var i = 0; i < result.Length; i++)
                result[i] += .5 * differences[i];
        }

        private void Accumulate(ReadOnlySpan<double> form)
        {
            for (var component = 0; component < _total.Length; component++)
                _total[component].Add(form[component]);
        }

        private static double[] ReadKnots(ReadOnlySpan<double> knots, ParameterInterval chart)
        {
            var result = new List<double> { chart.Min };
            foreach (var knot in knots)
                if (result[^1] < knot && knot < chart.Max)
                    result.Add(knot);
            result.Add(chart.Max);
            return result.ToArray();
        }
    }
}
