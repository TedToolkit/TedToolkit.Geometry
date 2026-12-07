// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts projected_pair_all.rs and projected_pair_monotone.rs in solidcore/src/curve/curve.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

/// <summary>Certifies maxima of the distance between two projected curves.</summary>
public static partial class CertifiedProjectedCurveMaxima
{
    /// <summary>Finds the isolated constrained maxima within the requested distance band.</summary>
    /// <param name="first">The first line, spline, or open ellipse arc.</param>
    /// <param name="second">The second line, spline, or open ellipse arc.</param>
    /// <param name="projection">The orthogonal projection plane. Its normal is normalized before use.</param>
    /// <param name="distanceTolerance">The finite nonnegative distance below the best maximum to retain.</param>
    /// <param name="minimumDistance">An optional nonnegative cutoff, reduced by the distance tolerance.</param>
    /// <param name="firstInterval">The first search interval or the first curve's finite natural domain.</param>
    /// <param name="secondInterval">The second search interval or the second curve's finite natural domain.</param>
    /// <param name="cancellationToken">Cancels certificate construction.</param>
    /// <returns>The retained isolated maxima in descending distance and then ascending parameter order.</returns>
    /// <remarks>Supports one affine piece per curve, or identical positive-weight spline definitions
    /// certified coordinate-monotone over a shared knot span, or identical noncircular open ellipse arcs.
    /// Interval limits are clipped to the natural domains.</remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentException">The projection plane is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A clipped interval or distance option is invalid.</exception>
    /// <exception cref="NotSupportedException">The pair is outside the supported classes, or isolation or retention could not be certified.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static CurvePairMaximum[] FindAll(ICurve3d first, ICurve3d second, PlaneProjection3d projection,
        double distanceTolerance = 0, double? minimumDistance = null, ParameterInterval? firstInterval = null,
        ParameterInterval? secondInterval = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        cancellationToken.ThrowIfCancellationRequested();
        ValidateDistanceOptions(distanceTolerance, minimumDistance);
        var normal = BSplineCurve.GetPointQueryNormal(projection);
        var a = Clip(first, firstInterval, nameof(firstInterval));
        var b = Clip(second, secondInterval, nameof(secondInterval));
        var query = new CornerQuery(first, second, a, b, normal, distanceTolerance, minimumDistance, cancellationToken);
        if (first is EllipticalArc3d arc && second is EllipticalArc3d otherArc && arc == otherArc)
            return new EllipseMaximumSearch(arc, query).Run();
        var splineA = ReadSpline(first);
        var splineB = ReferenceEquals(first, second) ? splineA : ReadSpline(second);
        if (ReadAffine(first, splineA, a) is { } affineA && ReadAffine(second, splineB, b) is { } affineB)
            return SolveAffine(query, affineA, affineB);
        return SolveMonotone(query, splineA, splineB);
    }

    private static void ValidateDistanceOptions(double distanceTolerance, double? minimumDistance)
    {
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        if (minimumDistance is { } limit && !(limit >= 0 && double.IsFinite(limit)))
            throw new ArgumentOutOfRangeException(nameof(minimumDistance));
    }

    private static ParameterInterval Clip(ICurve3d curve, ParameterInterval? requested, string name)
    {
        var low = Math.Max(curve.DomainStart, requested?.Min ?? curve.DomainStart);
        var high = Math.Min(curve.DomainEnd, requested?.Max ?? curve.DomainEnd);
        if (!(low < high && double.IsFinite(low) && double.IsFinite(high)))
            throw new ArgumentOutOfRangeException(name, "Projected maxima require a finite positive-width interval on each curve.");
        return new(low, high);
    }

    private static HomogeneousBSplineCurve? ReadSpline(ICurve3d curve) => curve switch
    {
        HomogeneousBSplineCurve homogeneous => homogeneous,
        BSplineCurve spline => HomogeneousBSplineCurve.FromCartesianCurve(spline),
        _ => null,
    };

    private static int FindOnlyKnotSpan(HomogeneousBSplineCurve spline, ParameterInterval requested)
    {
        var knots = spline.Knots;
        var degree = spline.Degree;
        var count = spline.ControlPoints.Length;
        if (degree < 1 || knots[0] != knots[degree] || knots[count] != knots[^1])
            return -1;
        var match = -1;
        for (var i = degree; i < count; i++)
        {
            if (!(knots[i] < knots[i + 1]))
                return -1;
            if (Math.Max(requested.Min, knots[i]) > Math.Min(requested.Max, knots[i + 1]))
                continue;
            if (match >= 0)
                return -1;
            match = i;
        }
        return match;
    }

    private static AffinePiece? ReadAffine(ICurve3d curve, HomogeneousBSplineCurve? spline, ParameterInterval interval)
    {
        if (curve is Line3d line)
            return new(Vector.From(line.Origin), Vector.From(line.Direction), 0);
        if (curve is LineSegment3d segment)
            return new(Vector.From(segment.Start), Vector.From(segment.End) - Vector.From(segment.Start), 0);
        if (spline is not { Degree: 1 })
            return null;
        var index = FindOnlyKnotSpan(spline, interval);
        if (index < 0)
            return null;
        var controls = spline.ControlPoints;
        var weight = controls[0].Weight;
        foreach (var control in controls)
            if (control.Weight != weight)
                return null;
        if (!(weight > 0))
            throw Refused("The affine spline requires a positive weight.");
        var start = Vector.From(controls[index - 1].Numerator) / weight;
        var delta = (Vector.From(controls[index].Numerator) - Vector.From(controls[index - 1].Numerator)) / weight;
        var width = (Interval)spline.Knots[index + 1] - spline.Knots[index];
        return new(start, delta / width, spline.Knots[index]);
    }

    private static CurvePairMaximum[] SolveAffine(CornerQuery query, AffinePiece a, AffinePiece b)
    {
        var da = query.Project(a.Derivative);
        var db = query.Project(b.Derivative);
        var lengthA = da.SquaredLength;
        var lengthB = db.SquaredLength;
        if (!(lengthA.Low > 0 && lengthB.Low > 0 && double.IsFinite(lengthA.High) && double.IsFinite(lengthB.High)))
            throw Refused("An affine projected direction cannot be certified nonzero.");

        return query.Construct(a.At, b.At, IsMaximum);

        bool IsMaximum(double s, double t, Vector delta)
        {
            var ds = delta.Dot(da) * (s == query.FirstRange.Min ? 2 : -2);
            var dt = delta.Dot(db) * (t == query.SecondRange.Min ? -2 : 2);
            if (ds.Low > 0 || dt.Low > 0)
                return false;
            if (ds.High < 0 && dt.High < 0)
                return true;
            throw Refused("The inward derivatives do not isolate a maximum at this corner.");
        }
    }

    private static NotSupportedException Refused(string reason) => new(reason);

    private readonly record struct AffinePiece(Vector Origin, Vector Derivative, double OriginParameter)
    {
        internal Vector At(double parameter) => At((Interval)parameter);

        internal Vector At(Interval parameter) => Origin + Derivative * (parameter - OriginParameter);
    }

    private readonly record struct Corner(CurvePairWitness Witness, double Distance, Interval Enclosure, Vector Delta);

    private readonly record struct IsolatedMaximum(Corner Point, Interval Objective);

    private sealed class CornerQuery(ICurve3d first, ICurve3d second, ParameterInterval firstRange, ParameterInterval secondRange,
        Vector3d normal, double tolerance, double? target, CancellationToken cancellationToken)
    {
        private readonly Vector _normal = Vector.From(normal);

        internal ParameterInterval FirstRange => firstRange;
        internal ParameterInterval SecondRange => secondRange;
        internal Vector3d Normal => normal;
        internal CancellationToken Cancellation => cancellationToken;

        internal Vector Project(Vector vector) => _normal.Cross(vector).Cross(_normal);

        internal CurvePairMaximum[] Construct(Func<double, Vector> firstAt, Func<double, Vector> secondAt,
            Func<double, double, Vector, bool> isMaximum)
        {
            var corners = new List<Corner>(4);
            foreach (var s in new[] { firstRange.Min, firstRange.Max })
                foreach (var t in new[] { secondRange.Min, secondRange.Max })
                    corners.Add(Evaluate(s, t, firstAt(s), secondAt(t)));
            var lower = Math.Max(corners.Max(c => c.Enclosure.Low), target ?? 0);
            var exclude = ((Interval)lower - tolerance).Low;
            var retained = new List<Corner>(4);
            foreach (var corner in corners)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (s, t) = (corner.Witness.FirstParameter, corner.Witness.SecondParameter);
                if (corner.Enclosure.High < exclude || !isMaximum(s, t, corner.Delta))
                    continue;
                if (PassesCutoff(corner))
                    retained.Add(corner);
            }
            return Accumulate(retained);
        }

        internal CurvePairMaximum[] RetainCertified(List<IsolatedMaximum> maxima)
        {
            var lower = Math.Max(maxima.Max(c => c.Point.Enclosure.Low), target ?? 0);
            var exclude = ((Interval)lower - tolerance).Low;
            var retained = new List<Corner>(maxima.Count);
            foreach (var maximum in maxima)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (maximum.Objective.High < exclude)
                    continue;
                if (maximum.Objective.High > maximum.Point.Enclosure.High)
                    throw Refused("An isolated root exceeds the feasible witness's arithmetic enclosure.");
                if (PassesCutoff(maximum.Point))
                    retained.Add(maximum.Point);
            }
            return Accumulate(retained);
        }

        private bool PassesCutoff(Corner candidate)
        {
            if (target is not { } required)
                return true;
            var threshold = (Interval)required - tolerance;
            if (candidate.Enclosure.High < threshold.Low)
                return false;
            if (candidate.Enclosure.Low < threshold.High)
                throw Refused("A maximum enclosure straddles the requested distance cutoff.");
            return true;
        }

        internal Corner Evaluate(double s, double t, Vector pa, Vector pb)
        {
            var delta = Project(pa - pb);
            var enclosed = Vector.SquareRoot(delta.SquaredLength);
            var aSide = s == firstRange.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
            var bSide = t == secondRange.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
            var a = first.Evaluate(s, aSide);
            var b = second.Evaluate(t, bSide);
            var distance = normal.Cross(a.OffsetFrom(b)).Cross(normal).Length;
            if (!(double.IsFinite(distance) && double.IsFinite(enclosed.Magnitude) &&
                distance >= enclosed.Low && distance <= enclosed.High))
                throw Refused("A projected distance lies outside its finite definition enclosure.");
            return new(new(s, t, aSide, bSide, a, b), distance, enclosed, delta);
        }

        private CurvePairMaximum[] Accumulate(List<Corner> retained)
        {
            if (retained.Count == 0)
                return [];
            var ordered = retained.OrderByDescending(c => c.Distance).ThenBy(c => c.Witness.FirstParameter)
                .ThenBy(c => c.Witness.SecondParameter).ToArray();
            var requiredUpper = ordered.Max(c => c.Enclosure.High);
            var exclude = ((Interval)ordered.Max(c => c.Enclosure.Low) - tolerance).Low;
            var cutoff = ordered[0].Distance - tolerance;
            var accepted = new List<Corner>(4);
            foreach (var corner in ordered)
                if (corner.Distance >= cutoff && !accepted.Any(other => SameCorner(corner, other)))
                    accepted.Add(corner);
            if (accepted.Max(c => c.Enclosure.High) < requiredUpper)
                throw Refused("Distance retention would discard the global objective enclosure.");
            foreach (var corner in ordered)
                if (corner.Enclosure.High >= exclude && !accepted.Any(other => SameCorner(corner, other)))
                    throw Refused("The arithmetic enclosures cannot establish the reported distance band.");
            return [.. accepted.Select(c => new CurvePairMaximum(c.Witness, c.Witness, c.Distance))];
        }

        private bool SameCorner(Corner a, Corner b) => Math.Abs(a.Distance - b.Distance) <= 1e-6 &&
            Near(a.Witness.FirstParameter, b.Witness.FirstParameter, first, firstRange) &&
            Near(a.Witness.SecondParameter, b.Witness.SecondParameter, second, secondRange);

        private static bool Near(double a, double b, ICurve3d curve, ParameterInterval search)
        {
            var naturalWidth = curve.DomainEnd - curve.DomainStart;
            return Math.Abs(a - b) <= Math.Max((1 + Math.Abs(a)) * 1e-10,
                1e-4 * (double.IsFinite(naturalWidth) ? naturalWidth : search.Length));
        }
    }
}
