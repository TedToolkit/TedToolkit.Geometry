// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts subdivision_parts in curve/curve/p8.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    private static bool SubdivisionSeparatesContacts(ICurve3d first, ParameterInterval firstRange,
        List<RoundedSplineControl[]> netsA, List<double> cutsA, ICurve3d second, ParameterInterval secondRange,
        List<RoundedSplineControl[]> netsB, List<double> cutsB)
    {
        const int maximumPairs = 4096;
        const int maximumLevels = 24;
        var firstPieces = ReadPieces(netsA, cutsA);
        var secondPieces = ReadPieces(netsB, cutsB);
        var size = Math.Max(SourceScale(first, firstRange), SourceScale(second, secondRange));
        foreach (var piece in firstPieces.Concat(secondPieces))
            foreach (var point in piece.Points)
                size = Math.Max(size, MaximumMagnitude(point));
        // A meeting at the numerical zero of the evaluated curves may be twice
        // that far apart on the exact curves represented by these hulls.
        var zero = ((Interval)(2 * Line3d.EffectiveZero) * (1 + (Interval)size)).High;
        if (!double.IsFinite(zero))
            return false;

        var a0 = Middle(firstPieces[0].Points[0]);
        var a1 = Middle(firstPieces[^1].Points[^1]);
        var b0 = Middle(secondPieces[0].Points[0]);
        var b1 = Middle(secondPieces[^1].Points[^1]);
        var chord = a1.Subtract(a0);
        if (b1.Subtract(b0).Dot(chord) < 0)
            (b0, b1) = (b1, b0);
        var change = b1.Subtract(a1).Subtract(b0.Subtract(a0));
        var plane = chord.Cross(change);
        Vector3d[] axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1), chord, change, plane];

        var pairs = new List<(ContactPiece First, ContactPiece Second)>();
        foreach (var a in firstPieces)
        foreach (var b in secondPieces)
            pairs.Add((a, b));
        for (var level = 0; level < maximumLevels; level++)
        {
            pairs.RemoveAll(pair => AreApart(pair.First, pair.Second));
            if (pairs.Count == 0)
                return true;
            var boxA = new ParameterInterval(
                Math.Max(firstRange.Min, pairs.Min(pair => pair.First.Start.Low)),
                Math.Min(firstRange.Max, pairs.Max(pair => pair.First.End.High)));
            var boxB = new ParameterInterval(
                Math.Max(secondRange.Min, pairs.Min(pair => pair.Second.Start.Low)),
                Math.Min(secondRange.Max, pairs.Max(pair => pair.Second.End.High)));
            if (TryReadContactSpans(first, boxA, out var localA, out _) && TryReadContactSpans(second, boxB, out var localB, out _) &&
                DerivativeConesSeparate(localA, localB))
                return true;
            if (level == maximumLevels - 1 || pairs.Count > maximumPairs / 4)
                return false;

            var next = new List<(ContactPiece First, ContactPiece Second)>(4 * pairs.Count);
            foreach (var (a, b) in pairs)
            {
                var (leftA, rightA) = a.Halve();
                var (leftB, rightB) = b.Halve();
                next.Add((leftA, leftB));
                next.Add((leftA, rightB));
                next.Add((rightA, leftB));
                next.Add((rightA, rightB));
            }
            pairs = next;
        }
        return false;

        bool AreApart(ContactPiece a, ContactPiece b)
        {
            foreach (var axis in axes)
                if (SeparatedAlong(a, b, axis))
                    return true;
            var pieceChord = Middle(a.Points[^1]).Subtract(Middle(a.Points[0]));
            var across = pieceChord.Cross(plane);
            return SeparatedAlong(a, b, across) || SeparatedAlong(a, b, pieceChord.Cross(across));
        }

        bool SeparatedAlong(ContactPiece a, ContactPiece b, Vector3d direction)
        {
            if (!direction.TryNormalizeDirection(out var unit))
                return false;
            var axis = new RoundedVector3d(unit);
            var margin = ((Interval)UpperNorm(axis) * zero).High;
            var left = Project(a.Points, axis);
            var right = Project(b.Points, axis);
            return ((Interval)right.Low).TightSubtract(left.High).Low > margin ||
                ((Interval)left.Low).TightSubtract(right.High).Low > margin;
        }

        static Interval Project(RoundedVector3d[] points, RoundedVector3d axis)
        {
            var hull = points[0].Dot(axis);
            for (var i = 1; i < points.Length; i++)
                hull = hull.Hull(points[i].Dot(axis));
            return hull;
        }

        static ContactPiece[] ReadPieces(List<RoundedSplineControl[]> nets, List<double> cuts)
        {
            var pieces = new ContactPiece[nets.Count];
            for (var i = 0; i < pieces.Length; i++)
                pieces[i] = new(nets[i], cuts[i], cuts[i + 1]);
            return pieces;
        }

        static Vector3d Middle(RoundedVector3d value) =>
            new(double.Lerp(value.X.Low, value.X.High, .5), double.Lerp(value.Y.Low, value.Y.High, .5),
                double.Lerp(value.Z.Low, value.Z.High, .5));

        static double SourceScale(ICurve3d curve, ParameterInterval range)
        {
            if (curve is HermiteCurve3d hermite)
            {
                var reach = Math.Max(hermite.StartDerivative.MaximumMagnitude, hermite.EndDerivative.MaximumMagnitude);
                var size = Math.Max(hermite.Start.MaximumMagnitude, hermite.End.MaximumMagnitude);
                return ((Interval)size + (Interval)reach / 3).High;
            }
            var bound = 0d;
            if (curve is BSplineCurve spline)
                foreach (var point in ReadContactSupport(spline, range))
                    bound = Math.Max(bound, point.MaximumMagnitude);
            return bound;
        }
    }

    private sealed class ContactPiece(RoundedSplineControl[] controls, Interval start, Interval end)
    {
        private (ContactPiece Left, ContactPiece Right)? _halves;

        internal Interval Start { get; } = start;
        internal Interval End { get; } = end;
        internal RoundedVector3d[] Points { get; } = Array.ConvertAll(controls, value => value.Project());

        internal (ContactPiece Left, ContactPiece Right) Halve()
        {
            if (_halves is { } previous)
                return previous;
            var (left, right) = BSplineSurface.BisectControlGrid(controls, controls.Length - 1, 0, alongU: true);
            // The net splits at the exact midpoint. Preserve that parameter
            // through the later enclosure of the surviving pairs.
            var midpoint = Start.TightMultiply(.5).TightAdd(End.TightMultiply(.5));
            var halves = (new ContactPiece(left, Start, midpoint), new ContactPiece(right, midpoint, End));
            _halves = halves;
            return halves;
        }
    }
}
