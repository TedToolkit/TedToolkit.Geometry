namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private sealed partial class FixedCurvePairDistanceSearch
    {
        private bool SearchLinearSource(IntersectionSpan a, IntersectionSpan b)
        {
            var line = a.Hull;
            var curve = b.Hull.Curve;
            var hasConstantProjection = true;
            foreach (var point in curve.ControlPoints)
                hasConstantProjection &= Math.Abs(point.OffsetFrom(b.Hull.Start).Dot(line.Unit)) <= Roundoff;
            if (hasConstantProjection)
            {
                // Sliding along the line leaves the receiver's normal equation unchanged.
                foreach (var hit in curve.SolvePointInSpans(line.Start, new(CurvePointQuery.Normal), b.Hull.Domain))
                    SearchLineSphere(a, b, hit.Parameters);
                return true;
            }

            var controls = new Vector3d[curve.ControlPoints.Length];
            var weights = new double[controls.Length];
            var edges = new Vector3d[curve.Degree];
            var blend = new double[checked(3 * controls.Length)];
            var weightScale = MaximumControlMagnitude(curve.Weights);
            for (var i = 0; i < controls.Length; i++)
            {
                weights[i] = curve.Weights.IsEmpty ? 1 : curve.Weights[i] / weightScale;
                controls[i] = curve.ControlPoints[i].OffsetFrom(line.Start).Scale(weights[i]);
            }
            for (var i = 0; i < edges.Length; i++)
                edges[i] = controls[i + 1].Subtract(controls[i]);
            var velocities = curve.Weights.IsEmpty ? edges : RationalVelocity(controls, weights, edges, blend);
            var tangentProjection = velocities.Select(tangent => tangent.Dot(line.Unit)).ToArray();

            // For Q = A + H/W and tangent numerator T, the normal foot has line coordinate
            // (H·T)/(W U·T). Substitution leaves a univariate Bernstein polynomial in v.
            var numerator = new Vector3d[controls.Length + velocities.Length - 1];
            var denominator = new double[numerator.Length];
            for (var i = 0; i < numerator.Length; i++)
            {
                var start = FillProductWeights(controls.Length - 1, velocities.Length - 1, i, blend, out var count);
                for (var k = 0; k < count; k++)
                {
                    var j = start + k;
                    var l = i - j;
                    var transverse = line.Unit.Scale(controls[j].Dot(velocities[l])).Subtract(controls[j].Scale(tangentProjection[l]));
                    numerator[i] = numerator[i].Add(transverse.Scale(blend[k]));
                    denominator[i] += weights[j] * tangentProjection[l] * blend[k];
                }
            }

            var coefficients = new double[checked(2 * numerator.Length - 1)];
            var degree = numerator.Length - 1;
            var squared = _target * _target;
            var maximum = 0d;
            var magnitude = 0d;
            for (var i = 0; i < coefficients.Length; i++)
            {
                var start = FillProductWeights(degree, degree, i, blend, out var count);
                var termMagnitude = 0d;
                for (var k = 0; k < count; k++)
                {
                    var j = start + k;
                    var l = i - j;
                    var firstTerm = numerator[j].Dot(numerator[l]);
                    var secondTerm = squared * denominator[j] * denominator[l];
                    coefficients[i] += (firstTerm - secondTerm) * blend[k];
                    termMagnitude += (Math.Abs(firstTerm) + Math.Abs(secondTerm)) * blend[k];
                }
                maximum = Math.Max(maximum, Math.Abs(coefficients[i]));
                magnitude = Math.Max(magnitude, termMagnitude);
            }

            var tolerance = Roundoff * magnitude;
            if (maximum <= tolerance)
                return SearchDegenerateLinearSource(a, b);
            for (var i = 0; i < coefficients.Length; i++)
                coefficients[i] /= maximum;
            foreach (var v in IsolateBernsteinRoots(coefficients, tolerance / maximum))
                MatchReceiverParameter(v);
            // The elimination polynomial can have a vanishing denominator at a true root.
            var velocityScale = MaximumControlMagnitude(tangentProjection);
            if (velocityScale > 0)
            {
                for (var i = 0; i < tangentProjection.Length; i++)
                    tangentProjection[i] /= velocityScale;
                foreach (var v in IsolateBernsteinRoots(tangentProjection, Roundoff))
                    MatchReceiverParameter(v);
            }
            SearchSecondBoundary(a, b, 0);
            SearchSecondBoundary(a, b, 1);
            return true;

            void MatchReceiverParameter(double v)
            {
                var tangent = CurvePairExtremumSearch.NormalTangent(b, v);
                var projection = tangent.TryNormalizeDirection(out var unit) ? line.Unit.Dot(unit) : 0;
                if (Math.Abs(projection) <= Roundoff)
                {
                    SearchLineSphere(a, b, new(v));
                    return;
                }
                var fraction = curve.Evaluate(v).OffsetFrom(line.Start).Dot(unit) / projection / line.Length;
                if (fraction < -Roundoff || fraction > 1 + Roundoff)
                    return;
                var u = line.FromChord(Math.Clamp(fraction, 0, 1));
                Add(a, b, u, v, u, v);
            }
        }

        private bool SearchDegenerateLinearSource(IntersectionSpan a, IntersectionSpan b)
        {
            var line = a.Hull;
            var curve = b.Hull.Curve;
            var cylinder = new PointQueryMetric(line.Start, line.Unit);
            if (IsAtTarget(cylinder.Offset(b.Hull.Start).Length) &&
                BuildPointQueryPolynomial(curve.ControlPoints, curve.Weights, cylinder).IsFlat)
            {
                foreach (var (u0, u1, v0, v1) in CurvePairExtremumSearch.ClipLineProjectionRanges(line, curve, b.Hull.Domain, Roundoff))
                {
                    if (u0 <= u1)
                        Add(a, b, u0, v0, u1, v1);
                    else
                        Add(a, b, u1, v1, u0, v0);
                }
                SearchFirstBoundary(a, b, 0);
                SearchFirstBoundary(a, b, 1);
                return true;
            }

            // A spherical receiver can have a constant-distance family at a single point
            // of the line. Two receiver points determine the sphere center on that line.
            var origin = b.Hull.Start.OffsetFrom(line.Start);
            var farthest = origin;
            var axialSeparation = 0d;
            for (var i = 1; i <= curve.Degree; i++)
            {
                var point = curve.Evaluate(i / (double)curve.Degree).OffsetFrom(line.Start);
                var separation = point.Subtract(origin).Dot(line.Unit);
                if (Math.Abs(separation) > Math.Abs(axialSeparation))
                    (farthest, axialSeparation) = (point, separation);
            }
            if (Math.Abs(axialSeparation) <= Roundoff)
                return false;
            var axial = farthest.Subtract(origin).Dot(farthest.Add(origin)) / (2 * axialSeparation);
            var center = line.Start.Along(line.Unit, axial);
            if (!IsAtTarget(b.Hull.Start.OffsetFrom(center).Length) ||
                !BuildPointQueryPolynomial(curve.ControlPoints, curve.Weights, new(center)).IsFlat)
                return false;
            var fraction = axial / line.Length;
            if (fraction >= -Roundoff && fraction <= 1 + Roundoff)
            {
                var u = line.FromChord(Math.Clamp(fraction, 0, 1));
                Add(a, b, u, 0, u, 1);
            }
            foreach (var v in CoordinateStationaryParameters(curve, line.Unit))
                SearchLineSphere(a, b, new(v));
            return true;
        }

        private void SearchLineSphere(IntersectionSpan a, IntersectionSpan b, ParameterInterval receiver)
        {
            var line = a.Hull;
            var displacement = b.Hull.Curve.Evaluate(receiver.Min).OffsetFrom(line.Start);
            var axial = displacement.Dot(line.Unit);
            var radial = displacement.Cross(line.Unit).Length;
            if (radial > _target + _distanceFloor)
                return;
            var difference = IsAtTarget(radial) ? 0 : _target - radial;
            var span = Math.Sqrt(difference * (_target + radial));
            AddRoot(axial - span);
            if (span != 0)
                AddRoot(axial + span);

            void AddRoot(double length)
            {
                var fraction = length / line.Length;
                if (fraction < -Roundoff || fraction > 1 + Roundoff)
                    return;
                var u = line.FromChord(Math.Clamp(fraction, 0, 1));
                Add(a, b, u, receiver.Min, u, receiver.Max);
            }
        }
    }
}
