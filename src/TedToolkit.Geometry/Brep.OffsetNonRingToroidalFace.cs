// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bounded outward torus rows in surface/torus.rs::create_offset_surface.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryOffsetNonRingToroidalFace(double distance, double tolerance, CancellationToken cancellationToken)
    {
        var face = _faces[0];
        var form = face.NurbsForm;
        if (face.SurfaceLabel is not TorusFaceLabel label ||
            !(label.MajorRadius > 0 && label.MinorRadius >= label.MajorRadius && double.IsFinite(label.MinorRadius)) ||
            _edges.Length != 4 || _vertices.Length != 4 || !IsSingleToroidalSpan(form) ||
            TryReadOffsetSplineSides(face) is not { } sides || sides.Any(side => side.Trim.Edge is null))
            return null;

        var frame = label.Frame;
        var roundoff = CertifiedGeometry.Gamma(512);
        var fitTolerance = Math.Min(tolerance, Math.Max(Tolerance, 1e-12)) / 4;
        if (!(Math.Abs(frame.XAxis.LengthSquared - 1) <= roundoff &&
              Math.Abs(frame.YAxis.LengthSquared - 1) <= roundoff && Math.Abs(frame.XAxis.Dot(frame.YAxis)) <= roundoff &&
              fitTolerance > 0))
            return null;

        if ((TryOffset(swapped: false) ?? TryOffset(swapped: true)) is not { } shifted)
            return null;
        if (!HasSameParameterToroidalSides(form, sides))
            return null;
        try
        {
            return ReplaceOffsetSplineChart(shifted.Form, label with { MinorRadius = shifted.Radius }, sides);
        }
        catch (NotSupportedException)
        {
            return null;
        }

        (BSplineSurface Form, double Radius)? TryOffset(bool swapped)
        {
            try
            {
                var authored = swapped ? form.SwapUV() : form;
                var first = frame.ToLocal(authored.ControlPoints[0]);
                var lastU = frame.ToLocal(authored.ControlPoints[6]);
                var lastV = frame.ToLocal(authored.ControlPoints[2]);
                if (PositiveArc(first.X, first.Y, lastU.X, lastU.Y) is not { } sweep ||
                    PositiveArc(double.Hypot(first.X, first.Y) - label.MajorRadius, first.Z,
                        double.Hypot(lastV.X, lastV.Y) - label.MajorRadius, lastV.Z) is not { } tube)
                    return null;

                var stepDomain = new Bounds2d(sweep, tube);
                var splineDomain = authored.ActiveSurfaceBounds;
                var signedDistance = swapped ? -distance : distance;
                var radius = label.MinorRadius + signedDistance;
                var sourceReach = roundoff * label.MajorRadius;
                var targetReach = roundoff * Math.Min(label.MajorRadius, radius);
                if (!(sourceReach > 0 && targetReach > 0))
                    return null;

                var expected = LocalForm(label.MinorRadius);
                if (!MatchesToroidalChart(authored, expected, frame, sourceReach) ||
                    !authored.HasAlignedToroidalSpanNormal(expected, frame, label.MajorRadius, label.MinorRadius))
                    return null;

                var source = SurfaceOfRevolution3d.CreateTorus(frame, label.MajorRadius, label.MinorRadius).WithStepDomain(stepDomain);
                if (!source.TryOffsetToroidal(signedDistance, Math.Max(double.Epsilon, Tolerance / 10), out var moved))
                    return null;

                // Native row translation keeps the authored rational denominator and knot vectors.
                var displaced = new BSplineSurface(2, 2, moved.ToBSplineSurface().ControlPoints,
                    authored.KnotsU, authored.KnotsV, authored.Weights);
                var expectedOffset = LocalForm(radius);
                if (!MatchesToroidalChart(displaced, expectedOffset, frame, targetReach) ||
                    !MatchesNativeToroidalRows(authored, displaced, label, radius, sourceReach, targetReach) ||
                    !displaced.HasAlignedToroidalSpanNormal(expectedOffset, frame, label.MajorRadius, radius) ||
                    !authored.CertifiesToroidalSpanOffset(displaced, signedDistance, fitTolerance, cancellationToken))
                    return null;

                return (swapped ? displaced.SwapUV() : displaced, radius);

                BSplineSurface LocalForm(double r) => SurfaceOfRevolution3d.CreateTorus(Frame3d.Identity, label.MajorRadius, r)
                    .WithStepDomain(stepDomain).ToBSplineSurface().Reparameterize(splineDomain);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }
    }

    private bool HasSameParameterToroidalSides(BSplineSurface form, SplineSheetSide[] sides)
    {
        foreach (var side in sides)
        {
            var edge = _edges[side.Trim.Edge!.Value.Index];
            var interval = edge.Interval;
            var uv = side.Trim.ParameterCurve;
            if (uv.DomainStart != interval.Min || uv.DomainEnd != interval.Max)
                throw new NotSupportedException("A non-ring toroidal offset requires four same-parameter spatial edges and UV trims.");
        }

        foreach (var side in sides)
        {
            var edge = _edges[side.Trim.Edge!.Value.Index];
            var interval = edge.Interval;
            var guide = ReadPolynomialSplineSheetTrim(side.Trim.ParameterCurve, interval);
            if (guide.Degree is not (1 or 2))
                return false;
            var affine = new LineSegment3d(side.Start, side.End).ToBSplineCurve().Reparameterize(interval).ElevateDegree(guide.Degree);
            if (!guide.Knots.SequenceEqual(affine.Knots) || !guide.ControlPoints.SequenceEqual(affine.ControlPoints))
                return false;

            // The exact affine guide traverses the isocurve in the spatial edge's parameter direction.
            var iso = IsoSection(form, side).Reparameterize(interval);
            var reach = Math.Max(1e-12, Math.Max(Tolerance, edge.Tolerance));
            if (!edge.Curve.TryBoundCorrespondenceGap(interval, iso, interval, out var gap) || !(gap <= reach))
                return false;
        }
        return true;
    }

    private static bool IsSingleToroidalSpan(BSplineSurface form) =>
        form is { DegreeU: 2, DegreeV: 2, ControlPointCountU: 3, ControlPointCountV: 3 } &&
        !form.Weights.IsEmpty && form.KnotsU[0] == form.DomainU.Start && form.KnotsU[^1] == form.DomainU.End &&
        form.KnotsV[0] == form.DomainV.Start && form.KnotsV[^1] == form.DomainV.End;

    private static ParameterInterval? PositiveArc(double firstX, double firstY, double lastX, double lastY)
    {
        if (!(double.Hypot(firstX, firstY) > 0 && double.Hypot(lastX, lastY) > 0))
            return null;
        const double degrees = 180 / Math.PI;
        var start = Math.Atan2(firstY, firstX) * degrees;
        var end = Math.Atan2(lastY, lastX) * degrees;
        if (end < start)
            end += 360;
        return end - start is > 0 and < 91 ? new ParameterInterval(start, end) : null;
    }

    private static bool MatchesToroidalChart(BSplineSurface authored, BSplineSurface expected, Frame3d frame, double reach)
    {
        if (!IsSingleToroidalSpan(expected) || !authored.KnotsU.SequenceEqual(expected.KnotsU) ||
            !authored.KnotsV.SequenceEqual(expected.KnotsV))
            return false;

        var first = expected.ControlPoints[0];
        if (!new Vector3d(first.X, first.Y, 0).TryNormalizeDirection(out var outward))
            return false;

        for (var i = 0; i < authored.ControlPoints.Length; i++)
        {
            var point = authored.ControlPoints[i];
            var weight = authored.Weights[i];
            var reference = expected.ControlPoints[i];
            var ratio = expected.Weights[i] / expected.Weights[0];
            // A common positive weight multiplier leaves the rational basis unchanged.
            if (!(weight > 0 && Math.Abs(weight / authored.Weights[0] - ratio) <= CertifiedGeometry.Gamma(128) * ratio) ||
                !Fits(point) || !Fits(ToroidalEuclideanControl(point, weight)))
                return false;

            bool Fits(Point3d world)
            {
                var local = frame.ToLocal(world);
                var error = local.OffsetFrom(reference).Length;
                // Each first orbit control must remain on the outward branch, including after homogeneous storage.
                return error <= reach && (i >= 3 || local.X * outward.X + local.Y * outward.Y > reach);
            }
        }
        return true;
    }

    private static bool MatchesNativeToroidalRows(BSplineSurface source, BSplineSurface offset, TorusFaceLabel label,
        double radius, double sourceReach, double targetReach)
    {
        var origin = label.Frame.Origin;
        var axis = label.Frame.ZAxis;
        var scale = radius / label.MinorRadius;
        var translation = (1 - scale) * label.MajorRadius;
        for (var row = 0; row < 3; row++)
        {
            var divisor = Math.Sqrt(Radial(ReadSource(row)).LengthSquared);
            if (!(divisor > sourceReach && double.IsFinite(divisor)))
                return false;
            for (var index = row; index < 9; index += 3)
            {
                var vector = ReadSource(index);
                var world = origin.Along(vector, scale).Along(Radial(vector).Divide(divisor), translation);
                var weight = source.Weights[index];
                var moved = ToroidalEuclideanControl(offset.ControlPoints[index], weight);
                var native = ToroidalEuclideanControl(world, weight);
                if (!(moved.OffsetFrom(native).Length <= targetReach))
                    return false;
            }
        }
        return true;

        Vector3d ReadSource(int i) => ToroidalEuclideanControl(source.ControlPoints[i], source.Weights[i]).OffsetFrom(origin);
        Vector3d Radial(Vector3d vector) => vector.Subtract(axis.Scale(vector.Dot(axis)));
    }

    private static Point3d ToroidalEuclideanControl(Point3d point, double weight) =>
        new(point.X * weight / weight, point.Y * weight / weight, point.Z * weight / weight);
}

public sealed partial class BSplineSurface
{
    internal bool CertifiesToroidalSpanOffset(BSplineSurface offset, double distance, double tolerance, CancellationToken cancellationToken = default) =>
        TryCertifyConicOffsetCandidate(offset, distance, tolerance, cancellationToken, out _);

    internal bool HasAlignedToroidalSpanNormal(BSplineSurface local, Frame3d frame, double majorRadius, double minorRadius)
    {
        var domain = ActiveSurfaceBounds;
        var scale = Math.Max(majorRadius, minorRadius);
        if (local.ActiveSurfaceBounds != domain || !(scale > 0 && double.IsFinite(scale)))
            return false;

        var first = local.ControlPoints[0];
        if (!new Vector3d(first.X, first.Y, 0).TryNormalizeDirection(out var radial) ||
            !frame.ToWorld(first.OffsetFrom(default).Subtract(radial.Scale(majorRadius))).TryNormalizeDirection(out var outward))
            return false;

        const int degree = 2;
        var actual = OffsetPolynomialPatch.Read(ExtractSectionControls(this, domain, degree, degree, frame.Origin, scale),
            degree, degree, rational: true).ReadReducedNormal();
        var controls = ExtractSectionControls(local, domain, degree, degree, default, scale);
        var x = frame.XAxis;
        var y = frame.YAxis;
        var z = frame.ZAxis;
        for (var i = 0; i < controls.Length; i++)
        {
            var c = controls[i];
            controls[i] = new(c.X * x.X + c.Y * y.X + c.Z * z.X,
                c.X * x.Y + c.Y * y.Y + c.Z * z.Y, c.X * x.Z + c.Y * y.Z + c.Z * z.Z, c.Weight);
        }
        var canonical = OffsetPolynomialPatch.Read(controls, degree, degree, rational: true).ReadReducedNormal();
        // Reduced rational normals differ from the chart normals by positive factors.
        // Anchor the outward side at the lower corner, then enclose alignment over the full cell.
        return actual.Dot(outward).AtCorner(upperU: false, upperV: false).Low > 0 &&
            canonical.Dot(outward).AtCorner(upperU: false, upperV: false).Low > 0 &&
            HasPositiveAlignment(actual.Dot(canonical), depth: 0);

        static bool HasPositiveAlignment(OffsetPolynomial alignment, int depth)
        {
            var bounds = alignment.Bounds;
            if (bounds.Low > 0)
                return true;
            if (bounds.High <= 0 || depth >= 8)
                return false;
            var (before, after) = alignment.Split(alongU: (depth & 1) == 0);
            return HasPositiveAlignment(before, depth + 1) && HasPositiveAlignment(after, depth + 1);
        }
    }
}
